"""Preserved actual short saturation: full any-interruption proof stays strict."""
from pathlib import Path
import base64,json,time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_groups import BodyReferenceContext,GroupProfile
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_geometry import BodyGeometry
from teleop_v2.model import RobotModel,SimulationProfile,PROJECT
from teleop_v2.motion import JointState,BrakeTrajectory

@pytest.fixture(scope='module')
def saved():
 f=json.loads((Path(__file__).parent/'fixtures/head-saturation-body46-v1.json').read_text())
 p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-owner40-v070-prospective.json')
 arm=SimulationProfile.load(PROJECT/'profiles/normal-teleop-owner40-owned-geometry-lookahead1-v1-prospective.json')
 geometry=BodyGeometry(RobotModel(profile=arm),root_pose_error_policy='fixed_world_floor_v1',root_translation_error_m=0.0002,root_rotation_error_rad=0.0006,native_box_policy='owned_immutable_constants_v1')
 return f,p,geometry

def restore(f):
 contexts={}
 for n,row in f['references'].items():
  x=dict(row)
  for k in ('state','brake_initial'):
   if x[k] is not None:x[k]=JointState.create(**x[k])
  if x['path_bytes'] is not None:x['path_bytes']=base64.b64decode(x['path_bytes'])
  contexts[n]=BodyReferenceContext(**x)
 targets={n:GroupTarget(x['mode'],tuple(x['values']),x['ordinary_s'])for n,x in f['targets'].items()}
 return contexts,targets,np.asarray(f['qpos'])

@pytest.mark.parametrize('sign',[1,-1])
def test_saturation_uses_lower_acceleration_fallback_and_complete_strict_proof(saved,sign):
 f,p,g=saved;contexts,targets,q=restore(f)
 if sign<0:
  x=contexts['head'];a=x.state.position.copy();a[0]*=-1;contexts['head']=BodyReferenceContext('hold',JointState.create(a),0.,0,None,None)
  x=targets['head'];a=list(x.values);a[0]*=-1;targets['head']=GroupTarget(x.mode,tuple(a),x.ordinary_s);q=q.copy();q[g.qids[14]]*=-1
 planner=BodyBatchPlanner(g,p,search_policy='arm_two_cycle_head_half_body_full_v1')
 plans=planner.propose(contexts,targets,q,submitted_ns=f['submitted_ns'],delay_s=f['delay_s'],deadline_ns=time.monotonic_ns()+500_000_000)
 assert plans is not None,planner.last_attempts
 head=next(x for x in plans if x.group=='head');assert head.velocity_scale==.75
 assert head.certificate.accepted and len(head.complete_body.axes)==20
 assert head.certificate.reason=='certified_signed_interval_cartesian_brake_enclosure'
 assert planner.last_attempts[0]['head_velocity_scale']==.75

@pytest.mark.parametrize('group',['left','right','head','torso','steering'])
def test_default_group_limits_stay_exact_and_only_slow_head_synthesis_changes(saved,group):
 _,p,_=saved;g=GroupProfile(p,group)
 assert np.array_equal(g.reference_acceleration,g.array('reference_acceleration'))
 if group=='head':
  slow=GroupProfile(p,'head',.75)
  assert np.array_equal(slow.reference_acceleration,g.reference_acceleration*.5)
  assert np.array_equal(slow.reference_jerk,g.reference_jerk)
  assert np.array_equal(slow.lower,g.lower)and np.array_equal(slow.upper,g.upper)
  assert slow.identity!=g.identity

def test_original_fast_curve_still_fails_complete_braking_proof(saved):
 f,p,g=saved;contexts,targets,q=restore(f);planner=BodyBatchPlanner(g,p,search_policy='arm_two_cycle_head_half_body_full_v1')
 # Restore the OLD velocity-only slow alternative; immutable limits/proof remain.
 for _,generator in planner.single.generators['head']:
  generator.profile.__dict__['reference_acceleration']=generator.profile.array('reference_acceleration')
  original=generator.propose
  generator.propose=lambda state,goal,original=original:original(state,targets['head'].values)
 assert planner.propose(contexts,targets,q,submitted_ns=f['submitted_ns'],delay_s=f['delay_s'],deadline_ns=time.monotonic_ns()+500_000_000) is None
 assert all(x['reason']=='joint_or_brake_envelope'for x in planner.last_attempts)
