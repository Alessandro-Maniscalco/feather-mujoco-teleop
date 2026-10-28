import json
import numpy as np,mujoco,pytest
from teleop_v2.model import SimulationProfile,RobotModel,PROJECT
from teleop_v2.planner import CollisionValidator,PathCertificate

@pytest.fixture(scope='module')
def model():return RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-prospective.json'))

def initial():return np.array(json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos'])

def transformed(q,yaw):
 out=q.copy();rotation=np.array([np.cos(yaw/2),0,0,np.sin(yaw/2)]);mujoco.mju_mulQuat(out[3:7],rotation,q[3:7]);out[0]+=.35;out[1]-=.27;return out

def test_global_planar_motion_preserves_every_actual_pair_distance(model):
 v=CollisionValidator(model);g=v.neck_geometry;first=np.r_[v.a,g.a];second=np.r_[v.b,g.b]
 a,b=mujoco.MjData(model.mj),mujoco.MjData(model.mj);a.qpos[:]=initial();b.qpos[:]=transformed(a.qpos,1.2)
 mujoco.mj_kinematics(model.mj,a);mujoco.mj_kinematics(model.mj,b)
 for x,y in zip(first,second):
  old=mujoco.mj_geomDistance(model.mj,a,int(x),int(y),.15,None);new=mujoco.mj_geomDistance(model.mj,b,int(x),int(y),.15,None)
  assert old==pytest.approx(new,abs=1e-7)
 delta=np.zeros(model.mj.nv);mujoco.mj_differentiatePos(model.mj,delta,1.,a.qpos,b.qpos)
 assert model.root_scene_drift_valid(a.qpos,b.qpos,delta)

def test_height_and_tilt_still_reject_at_original_bounds(model):
 origin=initial();delta=np.zeros(model.mj.nv);q=transformed(origin,.9);q[2]+=.000201
 mujoco.mj_differentiatePos(model.mj,delta,1.,origin,q);assert not model.root_scene_drift_valid(origin,q,delta)
 q=origin.copy();rotation=np.array([np.cos(.000201/2),np.sin(.000201/2),0,0]);mujoco.mju_mulQuat(q[3:7],rotation,origin[3:7]);mujoco.mj_differentiatePos(model.mj,delta,1.,origin,q)
 assert not model.root_scene_drift_valid(origin,q,delta)
 q=origin.copy();q[3:7]*=2;assert not model.root_scene_drift_valid(origin,q,delta)

@pytest.mark.parametrize('change',['floor_type','floor_tilt','world_obstacle'])
def test_new_world_geometry_or_tilt_cannot_use_this_policy(change):
 m=RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-prospective.json'));floor=m.mj.geom('floor').id
 if change=='floor_type':m.mj.geom_type[floor]=mujoco.mjtGeom.mjGEOM_BOX
 elif change=='floor_tilt':m.mj.geom_quat[floor]=[np.cos(.02),np.sin(.02),0,0]
 else:
  g=next(i for i in range(m.mj.ngeom)if m.mj.geom_bodyid[i]>0 and m.mj.geom_contype[i]);m.mj.geom_bodyid[g]=0
 with pytest.raises(ValueError):m.prove_flat_floor_invariance()

def test_native_guard_matches_python_for_random_original_states_and_boundaries(model):
 v=CollisionValidator(model);native=v.scene_native;assert native is not None
 origin=initial();certificate=PathCertificate(True,'guard parity fixture',1,1,.001,.2,model.identity,origin,1);rng=np.random.default_rng(191019)
 v.neck_geometry.static_envelope=(origin.copy(),.001)
 for i in range(200):
  q=transformed(origin,rng.uniform(-3,3));q[2]+=rng.uniform(-.0003,.0003)
  angle=rng.uniform(-.0003,.0003);rot=np.array([np.cos(angle/2),np.sin(angle/2),0,0]);old=q[3:7].copy();mujoco.mju_mulQuat(q[3:7],rot,old)
  for jid,bound in zip(v.scene_held_qids,v.scene_held_bounds):q[jid]+=rng.uniform(-1.1*bound,1.1*bound)
  reference=q[model.qpos_ids]+rng.uniform(-.0021,.0021,14)
  v.scene_native=None
  expected=v.drift_valid(certificate,q,reference);expected_static=v.neck_geometry.static_scene_contains(q)
  v.scene_native=native
  assert v.drift_valid(certificate,q,reference)==expected
  assert v.neck_geometry.static_scene_contains(q)==expected_static
 q=origin.copy();q[0]=float('nan')
 with pytest.raises(ValueError):v.scene_native_valid(origin,q)
