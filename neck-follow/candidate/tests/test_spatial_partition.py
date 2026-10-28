"""Exact-distance oracle and typed scene bounds for the normal-motion repair."""
import copy,json
import mujoco,numpy as np,pytest
from teleop_v2.model import SimulationProfile,RobotModel,PROJECT
from teleop_v2.planner import CollisionValidator

@pytest.fixture(scope='module')
def model():return RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-lift-prospective.json'))

def test_linear_lift_bound_has_matching_units_and_does_not_widen_base_or_steering(model):
 j=model.mj.joint('TwC').id;steer=model.mj.joint('BwL').id
 assert model.held_drift_bounds[model.mj.jnt_dofadr[j]]==.005
 assert model.joint_geometry_error[j]==.005
 assert model.held_drift_bounds[model.mj.jnt_dofadr[steer]]==.0002
 assert model.profile.raw['scene_translation_error_m']==.0002
 assert model.profile.raw['scene_rotation_error_rad']==.0002
 assert model.profile.raw['clearance_m']==.004
 assert model.profile.raw['chassis_floor_clearance_m']==.0003

@pytest.mark.parametrize('name,unit',[('TwC','radians'),('BwL','metres'),('root','metres'),('SpL','radians'),('NwC','radians'),('missing','metres')])
def test_held_override_cannot_target_wrong_units_or_controlled_joints(tmp_path,model,name,unit):
 raw=copy.deepcopy(model.profile.raw);raw['held_joint_error_bounds']={name:dict(unit=unit,max_delta=.005)}
 f=tmp_path/'p.json';f.write_text(json.dumps(raw))
 with pytest.raises(ValueError):RobotModel(profile=SimulationProfile.load(f))

def test_native_partition_matches_independent_exact_pair_distances(model):
 v=CollisionValidator(model);assert v.native is not None
 d=mujoco.MjData(model.mj);rng=np.random.default_rng(191026)
 indices=np.unique(np.r_[np.arange(0,len(v.a),200),np.flatnonzero(v.planes),np.flatnonzero(v.neck_geometry.coupled)])
 for trial in range(8):
  d.qpos[:]=model.mj.qpos0;d.qpos[model.qpos_ids]=np.minimum(model.profile.upper,np.maximum(model.profile.lower,d.qpos[model.qpos_ids]+rng.uniform(-.08,.08,14)))
  mujoco.mj_kinematics(model.mj,d)
  base=np.full(len(indices),.0001);required=base+rng.uniform(0,.04,len(indices));a,b=v.a[indices],v.b[indices]
  failed,margin,queries,point=v.native.partition(model.mj,d,a,b,base,required)
  exact=np.array([mujoco.mj_geomDistance(model.mj,d,int(x),int(y),float(r)+1e-8,None)for x,y,r in zip(a,b,required)])
  if point:assert exact[failed[0]]<base[failed[0]]and margin<0
  else:
   assert set(failed)==set(np.flatnonzero(exact<required))
   assert not np.any(exact<base)
  assert 0<=queries<=len(indices)

def test_spatial_proof_rejects_expired_deadline_and_real_point_overlap(model):
 v=CollisionValidator(model);g=v.neck_geometry
 q=model.mj.qpos0.copy();q[model.qpos_ids]=np.minimum(model.profile.upper,np.maximum(model.profile.lower,q[model.qpos_ids]))
 g.deadline_ns=1
 assert not g.refine_arm_box(q,q[model.qpos_ids],np.full(14,.002))[0]
 assert g.last_arm_partition['exhausted']
 d=mujoco.MjData(model.mj);mujoco.mj_kinematics(model.mj,d)
 failed,margin,_,point=v.native.partition(model.mj,d,np.array([502]),np.array([502]),np.array([.004]),np.array([.005]))
 assert point and list(failed)==[0]and margin<0

@pytest.mark.parametrize('seed',range(4))
def test_native_full_box_matches_python_full_cartesian_oracle(model,seed):
 import time
 v=CollisionValidator(model);g=v.neck_geometry
 initial=json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos']
 q=np.array(initial);rng=np.random.default_rng(seed);position=q[model.qpos_ids]+rng.uniform(-.002,.002,14);radius=np.full(14,.003)
 g.deadline_ns=time.monotonic_ns()+2_000_000_000;actual=g.refine_arm_box(q,position,radius)
 g.deadline_ns=time.monotonic_ns()+2_000_000_000;expected=g._refine_arm_box_python(q,position,radius)
 assert actual[0]==expected[0]
 if actual[0]:assert actual[1]>=0 and expected[1]>=0
