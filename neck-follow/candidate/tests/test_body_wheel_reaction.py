"""Original Quest guard replay and explicit simulator-local reaction controls."""
from pathlib import Path
import hashlib,json
import mujoco,numpy as np,pytest
from teleop_v2.model import PROJECT,SimulationProfile
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_dynamics import DynamicsLimits,BodyMeasuredGuard
from teleop_v2.body_plant import BodyPlant
from teleop_v2.body_physics_record import dtype_for
from teleop_v2.motion import JointState
from teleop_v2.wheel_geometry import POLICY
F=Path(__file__).parent/'fixtures';META=json.loads((F/'quest_first_guard_window_v1.json').read_text());RAW=(F/'quest_first_guard_window_v1.bin').read_bytes();assert hashlib.sha256(RAW).hexdigest()==META['binary_sha256'];ROWS=np.frombuffer(RAW,dtype=dtype_for(30,29,23))
ARM=SimulationProfile.load(PROJECT/'profiles/normal-teleop-owner40-work45-ceiling55-v1-prospective.json');BODY=BodyMotionProfile.load(PROJECT/'profiles/body-motion-owner40-v070-prospective.json');DYN=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json')
def plant(shaped=True,row=None):
 p=BodyPlant(ARM,BODY,META['initial_qpos'],META['park_position'],wheel_geometry_policy=POLICY,coupling_policy='measured_root_wheel_coupling_v1',timing_policy='observed_control_interval_v2',drive_limits=DYN.wheels,**(dict(end_control_policy='bounded_wheel_reaction_v1',root_limits=DYN.root)if shaped else{}))
 if row is None:return p
 m,d=p.model.mj,p.data;m.actuator_gainprm[:]=p._gains;m.actuator_biasprm[:]=p._bias;p.support_enabled=True;d.qpos[:]=row['qpos'];d.qvel[:]=row['qvel'];d.time=float(row['simulation_time_s']);d.qacc_warmstart[:]=row['qacc'];p.revision=int(row['times'][2]);mujoco.mj_forward(m,d)
 bias=m.actuator_biasprm[:,0]+m.actuator_biasprm[:,1]*d.actuator_length+m.actuator_biasprm[:,2]*d.actuator_velocity;d.ctrl[:]=(row['actuator_force']-bias)/m.actuator_gainprm[:,0];mujoco.mj_forward(m,d);p._interval_reference=JointState(*row['body_reference']);p._interval_wheels=JointState(*row['wheel_reference']);p.observe();return p

def advance(p,a,b):return p.advance_interval(JointState(*a['body_reference']),JointState(*b['body_reference']),JointState(*a['wheel_reference']),JointState(*b['wheel_reference']))

def test_original_full_window_reproduces_exact_first_guard_and_next_state():
 p=plant(False,ROWS[0]);guard=BodyMeasuredGuard(p,DYN,p._body_observation(p.observe()));failures=[]
 for a,b in zip(ROWS,ROWS[1:]):
  if b['times'][2]>META['fault_revision']:break
  o=advance(p,a,b);r=guard.check(o,JointState(*b['body_reference']),JointState(*b['wheel_reference']))
  assert np.max(abs(o.original.qpos-b['qpos']))<1e-12
  if not r.accepted:failures.append((int(b['times'][2]),r.reasons))
 assert failures==[(58661,('wheel_jerk','root_angular_jerk'))]

def test_shaped_full_window_and_original_local_braking_keep_every_guard():
 p=plant(True,ROWS[0]);guard=BodyMeasuredGuard(p,DYN,p._body_observation(p.observe()));oracle=mujoco.MjData(p.model.mj)
 for a,b in zip(ROWS,ROWS[1:]):
  mujoco.mj_copyData(oracle,p.model.mj,p.data);mujoco.mj_step(p.model.mj,oracle)
  o=advance(p,a,b);r=guard.check(o,JointState(*b['body_reference']),JointState(*b['wheel_reference']))
  assert r.accepted,(int(b['times'][2]),r.reasons)
  assert np.array_equal(o.original.qpos,oracle.qpos) and np.array_equal(o.original.qvel,oracle.qvel)
  assert np.array_equal(o.original.qacc,p.data.qacc) and np.array_equal(o.original.actuator_force,p.data.actuator_force)
 assert p.reaction_applied>0 and p.reaction_checks==len(ROWS)-1

@pytest.mark.parametrize('failure',['singular','nonfinite','infeasible','control_bounds'])
def test_failed_response_restores_ordinary_control_and_original_guard(monkeypatch,failure):
 a=next(r for r in ROWS if r['times'][2]==58660);b=next(r for r in ROWS if r['times'][2]==58661);old=plant(False,a);p=plant(True,a);guard=BodyMeasuredGuard(p,DYN,p._body_observation(p.observe()));expected=advance(old,a,b)
 if failure=='singular':monkeypatch.setattr(np.linalg,'cond',lambda _:float('inf'))
 elif failure=='nonfinite':monkeypatch.setattr(np.linalg,'solve',lambda *_:np.full(3,np.nan))
 elif failure=='infeasible':monkeypatch.setattr(p,'_reaction_jerk_valid',lambda *_:False)
 else:monkeypatch.setattr(np.linalg,'solve',lambda *_:np.full(3,1e10))
 out=advance(p,a,b);r=guard.check(out,JointState(*b['body_reference']),JointState(*b['wheel_reference']))
 assert not r.accepted and 'wheel_jerk'in r.reasons
 assert np.array_equal(p.data.ctrl,old.data.ctrl) and np.array_equal(out.original.qpos,expected.original.qpos)
 assert p.reaction_rejected==1 and p.reaction_applied==0

@pytest.mark.parametrize('policy,root,drive,timing',[('bad',DYN.root,DYN.wheels,'observed_control_interval_v2'),('bounded_wheel_reaction_v1',None,DYN.wheels,'observed_control_interval_v2'),('unshaped_v1',DYN.root,DYN.wheels,'observed_control_interval_v2'),('bounded_wheel_reaction_v1',DYN.root,None,'observed_control_interval_v2'),('bounded_wheel_reaction_v1',DYN.root,DYN.wheels,'current_reference_interval_v1')])
def test_explicit_matching_policy_and_existing_caps_required(policy,root,drive,timing):
 with pytest.raises(ValueError,match='reaction_policy'):
  BodyPlant(ARM,BODY,META['initial_qpos'],META['park_position'],timing_policy=timing,drive_limits=drive,end_control_policy=policy,root_limits=root)

def test_default_and_selected_model_identity_are_distinct_and_disabled_stays_off():
 old=plant(False);p=plant(True);assert p.model.identity!=old.model.identity and 'end_control_policy'not in old.actuation_policy
 for _ in range(30):
  out=p.step();assert not out.support_enabled and np.all(out.original.actuator_force==0)
 assert p.reaction_checks==p.reaction_attempts==0

def test_prospective_profile_changes_only_explicit_policy_and_no_numeric_field():
 a=json.loads((PROJECT/'profiles/normal-teleop-owner40-work45-ceiling55-v1-prospective.json').read_text());b=json.loads((PROJECT/'profiles/normal-teleop-owner40-work45-ceiling55-wheel-reaction-v1-prospective.json').read_text());assert b.pop('body_end_control_policy')=='bounded_wheel_reaction_v1'and a==b

def test_scratch_trials_leave_actual_solver_measurements_and_state_untouched():
 a=next(r for r in ROWS if r['times'][2]==58660);b=next(r for r in ROWS if r['times'][2]==58661);p=plant(True,a);prior=p.data.qacc.copy();p._integrate(p._reference_values(JointState(*a['body_reference']),JointState(*a['wheel_reference'])),1,acquire=False,retain_control=True);p._write_reference(p._reference_values(JointState(*b['body_reference']),JointState(*b['wheel_reference'])))
 fields=('qpos','qvel','qacc','qacc_warmstart','actuator_force','qfrc_constraint','efc_force');before={k:getattr(p.data,k).copy()for k in fields};t=p.data.time;p._bound_wheel_reaction(prior)
 assert p.reaction_applied==1 and p.data.time==t
 assert all(np.array_equal(getattr(p.data,k),v)for k,v in before.items())

def test_forward_reverse_and_early_finite_brake_preserve_all_physical_guards():
 from teleop_v2.body_drive import WheelPlanner
 from teleop_v2.wheel_motion import ProportionalWheelBrake
 import time
 p=plant(True)
 for _ in range(500):p.step()
 assert p.enable_support();body=JointState.create(p.data.qpos[p.body_qids]);wheel=JointState.create(p.data.qpos[p.wheel_qids]);guard=BodyMeasuredGuard(p,DYN,p._body_observation(p.observe()));signs=[];brakes=0
 for target,cutoff in ((1.,None),(-1.,.08),(1.,.14)):
  plan=WheelPlanner(DYN.wheels).propose(wheel,np.full(3,target),.17,deadline_ns=time.monotonic_ns()+1_000_000_000);assert plan is not None
  path=plan.scheduled;t=0.;braking=False
  while t<path.duration+.2:
   t+=.002
   if cutoff is not None and not braking and t>=cutoff:
    path=ProportionalWheelBrake(wheel,DYN.wheels).export();t=.002;braking=True;brakes+=1
   end=path.sample(min(t,path.duration))
   if t>=path.duration:end=JointState.create(end.position)
   measured=p.advance_interval(body,body,wheel,end);result=guard.check(measured,body,end);assert result.accepted,result.reasons
   signs.append(float(np.mean(measured.wheels.velocity)));wheel=end
 assert min(signs)<-.01 and max(signs)>.01 and brakes==2
 assert np.max(abs(wheel.velocity))==0 and np.max(abs(wheel.acceleration))==0

def test_typed_configuration_selects_only_explicit_profile_policy():
 from teleop_v2.body_configuration import BodyConfiguration
 from teleop_v2.body_inputs import BodyInputPolicy
 controls=BodyInputPolicy(binding='l3-r3-robot-relative-v1',deadzone=.15,forward_m_s=.25,yaw_rad_s=.4,lift_m_s=.02)
 identities=[]
 for name,selected in [('normal-teleop-owner40-work45-ceiling55-v1-prospective.json',False),('normal-teleop-owner40-work45-ceiling55-wheel-reaction-v1-prospective.json',True)]:
  cfg=BodyConfiguration.create(PROJECT/'profiles'/name,PROJECT/'profiles/body-motion-owner40-v070-prospective.json',PROJECT/'profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json',META['initial_qpos'],META['park_position'],controls,arm_control_policy='ik_position_v1',scheduling_policy='end_cycle_complete_batch_v1',actuation_timing_policy='observed_control_interval_v2')
  p=cfg.plant();assert (p._reaction_probe is not None)is selected;assert (p.root_limits==DYN.root)is selected;identities.append((cfg.identity,p.model.identity))
 assert identities[0][0]!=identities[1][0] and identities[0][1]!=identities[1][1]
