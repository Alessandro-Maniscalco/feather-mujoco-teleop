"""Native-original base entry and retained final-fence regressions."""
from pathlib import Path
import sys,time,json
sys.path.insert(0,str(Path(__file__).resolve().parent))
import numpy as np
import pytest
from test_runtime import rig,target
from teleop_v2.motion import JointState
from teleop_v2.body_drive import BaseKinematics


def test_original_cw_wheel_reaction_does_not_block_stationary_base_steering(rig):
 rt,f=rig
 report=json.loads((Path(__file__).resolve().parent/'fixtures/native_cw_original_v1.json').read_text())
 row=min(report['phases']['clockwise'],key=lambda r:abs(r['revision']-5346))
 assert row['revision']==5346
 q=rt.body.state.position.copy();q[17:]=row['steering'][0]
 m=JointState.create(q,np.r_[np.zeros(17),row['steering'][1]],np.r_[np.zeros(17),row['steering'][2]])
 qref=q.copy();qref[17:]=row['steering_reference'][0]
 ref=JointState.create(qref,np.r_[np.zeros(17),row['steering_reference'][1]],np.r_[np.zeros(17),row['steering_reference'][2]])
 measured=JointState.create(*row['wheel'][:3]);wheel=JointState.create(*row['wheel_reference'])
 args=dict(body_reference=ref,wheel_reference=wheel,measured_body=m,measured_wheels=measured,root_velocity=row['root_velocity'],root_acceleration=row['root_acceleration'])
 old=BaseKinematics(rt.model,rt.body_profile,rt.dynamics.wheels,stop_policy='rolling_planar_speed_v1')
 assert old.coordinated_request(0.,-.24,**args).brake_before_steering
 new=BaseKinematics(rt.model,rt.body_profile,rt.dynamics.wheels,stop_policy='rhoda_aligned_v1')
 result=new.coordinated_request(0.,-.24,**args)
 assert not result.brake_before_steering
 assert max(abs(measured.velocity))>.002 and max(abs(np.asarray(row['root_velocity'])[[0,1,5]]))<.002
 beyond=JointState.create(measured.position,[.0021/module.radius_m for module in new.modules],measured.acceleration)
 new.withdraw();args['measured_wheels']=beyond
 assert new.coordinated_request(0.,-.24,**args).brake_before_steering


@pytest.mark.parametrize('phase',['checker','binding'])
def test_original_expiry_crossed_during_work_is_fenced_before_actuation(rig,monkeypatch,phase):
 rt,f=rig;f.acquire();target(rt,f,'left');seen=[];delayed=[]
 name={'checker':'_snapshot_collision','binding':'_bind_interval'}[phase]
 owner=rt;old=getattr(owner,name)
 def slow(*args,**kwargs):
  result=old(*args,**kwargs)
  if not delayed:delayed.append(True);time.sleep(.205);f.health()
  return result
 monkeypatch.setattr(owner,name,slow)
 rt.step(sink=lambda o,g,r,w:seen.append(rt.last_applied_interval))
 assert delayed and seen and all(next(a[1]for a in row['axes']if a[0]=='left')!='pursuit'for row in seen)
 assert rt.plant.support_enabled and not rt.faults


def test_short_clockwise_turn_executes_with_arm_motion_and_local_stop(rig,tmp_path):
 import math,gzip
 from dataclasses import replace
 from teleop_v2.body_inputs import BodyControls
 from teleop_v2.domain import MotionMode
 rt,f=rig;f.acquire();intents={side:target(rt,f,side,.02)for side in ('left','right')};q0=rt.body.state.position.copy();samples=[]
 for row in range(110):
  began=time.monotonic();f.health();t=row*.04
  if row<100:
   for side,ix in [('left',slice(0,7)),('right',slice(7,14))]:
    now=time.monotonic_ns();intent=replace(intents[side],sequence=row+2,source=f.proof.map(now,now),presented_frame=f.frame);intents[side]=intent
    assert rt.supervisor.submit_intent(intent,now);rt.arm_intents[side]=intent;rt.supervisor.channels[side].mode=MotionMode.ACTIVE
    q=q0[ix].copy();q[0]+=(.10 if side=='left'else-.10)*math.sin(t)
    rt._replace(side,q,intent.source,now)
   left=(0.,0.)if row<5 else(.65,0.)
   assert f.action('body',presented_frame=f.shown(),body_controls=BodyControls(left,(0.,0.),False,False)).accepted
  elif row==100:assert f.state('b',True).accepted
  rt.step(sink=lambda o,g,r,w:samples.append(dict(revision=o.original.revision,sample_ns=o.original.sample_ns,simulation_s=o.original.simulation_time_s,yaw_velocity=float(o.original.qvel[5]),wheel_velocity=o.wheels.velocity.tolist(),effort=o.body_effort.tolist(),wheel_effort=o.wheel_effort.tolist(),accepted=g.accepted,stop=rt.supervisor.stop_latched)))
  assert not rt.faults,rt.faults
  time.sleep(max(0.,.04-(time.monotonic()-began)))
 before=[r for r in samples[-600:-200]if not r['stop']];mean=float(np.mean([r['yaw_velocity']for r in before]))
 with gzip.open(tmp_path/'cw-motion-originals.jsonl.gz','wt',compresslevel=5)as stream:
  for r in samples:stream.write(json.dumps(r,separators=(',',':'))+'\n')
 (tmp_path/'cw-motion-summary.json').write_text(json.dumps(dict(simulation_seconds=4.4,commanded_seconds=4.,mean_clockwise_rad_s=mean,all_guards=all(r['accepted']for r in samples),support=rt.plant.support_enabled,stop_latched=rt.supervisor.stop_latched),indent=2)+'\n')
 assert mean<-.1 and all(r['accepted']for r in samples)
 assert rt.supervisor.stop_latched and rt.plant.support_enabled
 assert all(rt.body.mode(side)!='pursuit'for side in ('left','right'))
 print(dict(mean_clockwise_rad_s=mean))
