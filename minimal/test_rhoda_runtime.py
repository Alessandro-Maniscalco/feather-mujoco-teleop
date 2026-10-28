"""Revised Rhoda constraints, local Hold and deletion regressions."""
from pathlib import Path
import sys,time
sys.path.insert(0,str(Path(__file__).resolve().parent))
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from test_runtime import rig,target
from teleop_v2.motion import JointState,BrakeTrajectory
from teleop_v2.mapping import Pose,matrix_quaternion
from teleop_v2.body_inputs import BodyControls
from rhoda_guard import RhodaJointGuard


def test_active_policy_has_no_native_numeric_or_wheel_reaction_solver(rig):
 rt,f=rig
 assert rt.configuration.motion_policy=='rhoda_joint_collision_live_swerve_v1'
 assert rt.guard.backend_diagnostics['policy']=='rhoda_joint_numpy_v1'
 assert rt.plant.end_control_policy=='unshaped_v1' and rt.plant._reaction_probe is None
 assert rt.plant.reference_constraint_policy=='joint_position_velocity_v1'
 assert not hasattr(rt,'numerical_reserve') and not hasattr(rt.guard,'_numeric')
 assert all(not r.enforce_brake_envelope for r in rt.body._refs.values())
 assert not rt.wheels.reference.enforce_brake_envelope


def test_local_deceleration_does_not_consult_stopping_envelopes(rig,monkeypatch):
 rt,f=rig
 import teleop_v2.motion as motion
 monkeypatch.setattr(motion,'brake_bounds',lambda *args:(_ for _ in ()).throw(AssertionError('obsolete envelope calculation')))
 profile=replace(rt.body_profile,axes=tuple(replace(a,max_brake_time_s=1e-9,max_brake_travel=1e-9)for a in rt.body_profile.axes))
 from teleop_v2.body_groups import GroupProfile
 p=GroupProfile(profile,'head');s=JointState.create([0.,0.],[.2,-.2],[0.,0.])
 path=BrakeTrajectory(s,p,enforce_envelope=False)
 assert path.envelope_time is None and path.envelope_travel is None
 assert np.max(abs(path.sample(path.duration).velocity))==0.
 with pytest.raises(AssertionError,match='obsolete envelope'):BrakeTrajectory(s,p)
 # Active arm/wheel SoftStop paths share this uncapped local law.
 rt.body._refs['left'].state=JointState.create(rt.body._refs['left'].state.position,[.1]*7)
 now=time.monotonic_ns();rt.body.replace('left',rt.body._refs['left'].state.position,now+200_000_000,now);rt.body.brake('left')
 rt.wheels.reference.state=JointState.create([0.]*3,[.1]*3)
 rt.wheels.replace([.2]*3,now+200_000_000,now);rt.wheels.brake()
 assert rt.body.mode('left')=='braking' and rt.wheels.reference.mode=='braking'


def test_joint_guard_accepts_tuning_derivatives_but_rejects_actual_constraints(rig):
 rt,f=rig;p=rt.plant
 initial=p._body_observation(p.observe());o=p.advance_interval(rt.body.state,rt.body.state,rt.wheels.state,rt.wheels.state)
 def guard():return RhodaJointGuard(p,rt.dynamics,initial)
 assert guard().check(o,rt.body.state,rt.wheels.state).accepted
 raw=o.original
 # Keep all fields coherent while giving finite acceleration an arbitrary value.
 acc=np.full_like(raw.qacc,1e6);coherent=replace(raw,qacc=acc,arm_acceleration=acc[p.model.dof_ids].copy())
 high=replace(o,original=coherent,body=JointState.create(o.body.position,o.body.velocity,acc[p.body_dofs]),wheels=JointState.create(o.wheels.position,o.wheels.velocity,acc[p.wheel_dofs]))
 reference=JointState.create(rt.body.state.position+.0001,rt.body.state.velocity,np.full(20,1e6))
 assert guard().check(high,reference,rt.wheels.state).accepted
 p._reference_values(reference,JointState.create(rt.wheels.state.position,acceleration=[1e6]*3))
 bad=JointState.create(reference.position,np.full(20,2.),reference.acceleration)
 assert 'body_reference_velocity'in guard().check(o,bad,rt.wheels.state).reasons
 badq=reference.position.copy();badq[0]=p.limits.upper[0]+.01
 assert 'reference_joint_position'in guard().check(o,JointState.create(badq),rt.wheels.state).reasons
 force=raw.actuator_force.copy();force[p.body_actuators[0]]=101.
 effort=o.body_effort.copy();effort[0]=101.
 changed=replace(o,original=replace(raw,actuator_force=force,arm_effort=effort[:14].copy()),body_effort=effort)
 assert 'body_effort'in guard().check(changed,rt.body.state,rt.wheels.state).reasons
 v=raw.qvel.copy();v[p.body_dofs[0]]=1.21
 changed=replace(o,original=replace(raw,qvel=v,arm_velocity=v[p.model.dof_ids].copy()),body=JointState.create(o.body.position,v[p.body_dofs],o.body.acceleration))
 assert 'body_velocity'in guard().check(changed,rt.body.state,rt.wheels.state).reasons
 assert 'incoherent_or_nonfinite_body_observation'in guard().check(replace(o,body_effort=effort),rt.body.state,rt.wheels.state).reasons
 g=guard();assert g.check(o,rt.body.state,rt.wheels.state).accepted
 assert 'missing_or_nonadvancing_actual_physics_sample'in g.check(o,rt.body.state,rt.wheels.state).reasons


def test_invalid_new_target_holds_only_affected_arm_before_planning(rig):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');rt.step();f.health()
 original=rt.body.deadline('left');old=rt.supervisor.channels['left'].latest
 p,r=rt.last_observation.wrist_in_base('left');now=time.monotonic_ns()
 bad=replace(old,sequence=2,source=f.proof.map(now,now),goal=Pose(tuple(p+np.array([.21,0.,0.])),matrix_quaternion(r)))
 rt.supervisor.channels['left'].latest=bad;submitted=[]
 rt.workers={'left':SimpleNamespace(poll=lambda:None,submit=lambda job:submitted.append(job))}
 try:
  rt._arms(now)
  assert rt.body.mode('left')!='pursuit' and rt.body.mode('right')=='pursuit'
  assert not submitted and 'left'not in rt.pending
  event=rt.events[-1];assert event['kind']=='target_rejection' and event['reason']=='target_pose_jump'
  assert event['source']is bad.source and event['physics_revision']==rt.last_observation.revision
  assert rt.body.deadline('left')==original and rt.plant.support_enabled and not rt.faults
 finally:rt.workers={}


def test_torso_position_goal_keeps_requested_speed_and_neutral_hold(rig):
 rt,f=rig
 for right in ((0.,0.),(0.,-.7)):
  assert f.action('body',presented_frame=f.shown(),body_controls=BodyControls((0.,0.),right,False,False)).accepted
 now=time.monotonic_ns();intent=rt._fresh_body(now);rt._commands(now)
 ref=rt.body._refs['torso']
 assert not ref.velocity_control and ref.request.target_position==[rt.body_profile.upper[16]]
 assert ref.request.max_velocity==[abs(intent.lift_m_s)] and 0<abs(intent.lift_m_s)<=.02
 assert f.action('body',presented_frame=f.shown(),body_controls=BodyControls((0.,0.),(0.,0.),False,False)).accepted
 rt._fence(time.monotonic_ns(),time.monotonic_ns()+2_000_000)
 assert rt.body.mode('torso')!='pursuit'


def test_bounded_continuous_targets_move_arms_head_base_and_torso(rig,tmp_path):
 import math,json,gzip
 from teleop_v2.workers import Result
 rt,f=rig;f.acquire();q0=rt.body.state.position.copy();selected={};samples=[];jobs=[]
 class Worker:
  result=None
  def __init__(self,side):self.side=side
  def poll(self):value=self.result;self.result=None;return value
  def submit(self,job):
   now=time.monotonic_ns();jobs.append(job.identity)
   self.result=Result(job.identity,job.deadline_ns,now,now,dict(accepted=True,target=selected[self.side].tolist(),configuration=rt.configuration.identity,model=rt.model.identity),None)
   return True
 rt.workers={side:Worker(side)for side in ('left','right')}
 try:
  for row in range(60):
   began=time.monotonic();f.health();t=row*.04
   if row<48:
    q=q0.copy();q[0]+=.16*math.sin(t);q[7]-=.16*math.sin(t);q[3]-=.10*math.sin(t);q[10]+=.10*math.sin(t)
    selected={'left':q[:7].copy(),'right':q[7:14].copy()}
    full=rt.last_observation.qpos.copy();full[rt.plant.body_qids]=q
    goals=rt.model.wrist_poses(full)
    for side in ('left','right'):f.arm(side,Pose(tuple(goals[side].translation),matrix_quaternion(goals[side].rotation)))
    pitch=.12*math.sin(t)
    assert f.action('head',presented_frame=f.shown(),head_orientation=(math.sin(pitch/2),0.,0.,math.cos(pitch/2))).accepted
    controls=BodyControls((0.,0.),(0.,0.),False,False)if row==0 else BodyControls((0.,-.55),(0.,-.6),False,False)
    assert f.action('body',presented_frame=f.shown(),body_controls=controls).accepted
   elif row==48:assert f.state('b',True).accepted
   rt.step(sink=lambda o,g,r,w:samples.append(dict(revision=o.original.revision,sample_ns=o.original.sample_ns,simulation_s=o.original.simulation_time_s,position=o.body.position.tolist(),velocity=o.body.velocity.tolist(),effort=o.body_effort.tolist(),reference_position=r.position.tolist(),reference_velocity=r.velocity.tolist(),wheels=o.wheels.position.tolist(),wheel_velocity=o.wheels.velocity.tolist(),wheel_effort=o.wheel_effort.tolist(),root=o.original.qpos[:3].tolist(),accepted=g.accepted,reasons=g.reasons)))
   assert not rt.faults,rt.faults
   time.sleep(max(0.,.04-(time.monotonic()-began)))
  a=np.array([row['position']for row in samples]);w=np.array([row['wheels']for row in samples]);root=np.array([row['root']for row in samples])
  excursions=dict(left=float(np.ptp(a[:,0])),right=float(np.ptp(a[:,7])),head=float(np.ptp(a[:,15])),torso=float(np.ptp(a[:,16])),wheel=float(np.ptp(w[:,0])),base=float(np.max(np.linalg.norm(root-root[0],axis=1))))
  (tmp_path/'rhoda-bounded-motion.json').write_text(json.dumps(dict(diagnostic_only=True,simulation_seconds=2.4,commanded_seconds=1.92,jobs=len(jobs),excursions=excursions,signed_base_delta=(root[-1]-root[0]).tolist(),signed_torso_delta=float(a[-1,16]-a[0,16]),signed_wheel_delta=(w[-1]-w[0]).tolist(),all_joint_guards=all(r['accepted']for r in samples),events=[e['reason']for e in rt.events if e.get('kind')=='target_rejection']),indent=2)+'\n')
  with gzip.open(tmp_path/'rhoda-bounded-originals.jsonl.gz','wt',compresslevel=5)as stream:
   for sample in samples:stream.write(json.dumps(sample,separators=(',',':'))+'\n')
  with gzip.open(tmp_path/'rhoda-bounded-inputs.jsonl.gz','wt',compresslevel=5)as stream:
   for command in f.command_rows:stream.write(json.dumps(command,separators=(',',':'))+'\n')
  assert all(row['accepted']for row in samples)
  assert all(excursions[k]>.01 for k in ('left','right','head','wheel')) and excursions['torso']>.001 and excursions['base']>.005,excursions
  assert not any(e.get('kind')=='target_rejection'for e in rt.events)
  assert root[-1,0]-root[0,0]>.005 and a[-1,16]-a[0,16]>.001
  assert rt.stats['targets']>20 and rt.supervisor.stop_latched and rt.plant.support_enabled
  assert all(rt.body.mode(side)!='pursuit'for side in ('left','right'))
  print(excursions)
 finally:rt.workers={}


def test_submitted_target_keeps_original_expiry_without_old_lag_certificate(rig):
 from teleop_v2.workers import Result
 rt,f=rig;f.acquire();old=target(rt,f,'left');now=time.monotonic_ns();p,r=rt.last_observation.wrist_in_base('left')
 source=replace(old.source,earliest_ns=now-110_000_000,latest_ns=now-110_000_000,original_ns=now-110_000_000)
 old=replace(old,sequence=2,source=source,goal=Pose(tuple(p),matrix_quaternion(r)))
 latest=replace(old,sequence=3,source=f.proof.map(now,now))
 rt.supervisor.channels['left'].latest=latest
 deadline=now+20_000_000;identity='original-source-no-lag-certificate'
 q=rt.body.state.position[:7].copy();q[0]+=.01
 result=Result(identity,deadline,now-2_000_000,now-1_000_000,dict(accepted=True,target=q.tolist(),configuration=rt.configuration.identity,model=rt.model.identity),None)
 rt.pending['left']=(identity,old,now-2_000_000,deadline)
 rt.workers={'left':SimpleNamespace(poll=lambda:result,submit=lambda job:False)}
 try:
  rt._arms(now)
  assert rt.stats['targets']==1 and rt.arm_intents['left']is old
  assert rt.sources['left']is source and rt.body.deadline('left')==source.earliest_ns+200_000_000
  assert rt.body.deadline('left')<latest.source.earliest_ns+200_000_000
 finally:rt.workers={}


def test_one_measured_snapshot_per_cycle_and_stop_after_checker(rig,monkeypatch):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');seen=[];original=rt.collision.check;start=rt.last_observation.revision
 def check(q,reference=None):
  seen.append((rt.last_observation.revision,reference))
  result=original(q,reference)
  if len(seen)==1:assert f.state('b',True).accepted
  return result
 monkeypatch.setattr(rt.collision,'check',check)
 samples=[];rt.step(sink=lambda o,g,r,w:samples.append(rt.last_applied_interval))
 assert seen==[(start,None)]
 assert rt.collision_sample['reference']is None and rt.collision_sample['result'].snapshot=='measured'
 assert all(row['stop_latched']for row in samples)
 assert all(all(axis[1]!='pursuit'for axis in row['axes'])for row in samples)
 assert rt.plant.support_enabled and not rt.faults


def test_rejected_target_does_not_change_generator_velocity_setting():
 from test_runtime import configuration,CANDIDATE
 from teleop_v2.target_references import TargetExecutor
 from teleop_v2.body_groups import GroupProfile
 profile=GroupProfile(configuration(CANDIDATE).load()[1],'head');now=time.monotonic_ns()
 ref=TargetExecutor(JointState.create([0.,0.]),profile,enforce_brake_envelope=False)
 cap=profile.reference_velocity*.5
 ref.replace([.1,.1],now+200_000_000,now,max_velocity=cap)
 before=tuple(ref.request.max_velocity);deadline=ref.deadline_ns
 with pytest.raises(ValueError,match='position_target_outside_profile'):
  ref.replace(profile.upper+1.,now+100_000_000,now,max_velocity=cap*.5)
 assert tuple(ref.request.max_velocity)==before and ref.deadline_ns==deadline and ref.mode=='pursuit'
