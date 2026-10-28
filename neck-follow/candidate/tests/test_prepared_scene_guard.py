import numpy as np,pytest
from teleop_v2.distance_batch import NativeDistanceBatch

@pytest.fixture
def args():
 origin=np.zeros(40);origin[3]=1
 return origin,np.array([7,8],dtype=np.int64),np.array([.005,.002]),np.arange(10,24,dtype=np.int64)

def test_prepared_constants_owned_and_dynamic_calls_match_generic(args):
 origin,held,bounds,tracked=args;n=NativeDistanceBatch();rng=np.random.default_rng(191019)
 check=n.prepare_floor_scene_guard(40,held,bounds,tracked,.0002,.0002,.002)
 oldheld,oldbounds,oldtracked=held.copy(),bounds.copy(),tracked.copy()
 held[:]=39;bounds[:]=2;tracked[:]=39
 for _ in range(300):
  q=origin.copy();q[2]=rng.uniform(-.0003,.0003);q[7:9]=rng.uniform(-.006,.006,2)
  a=rng.uniform(-.0003,.0003);q[3:7]=[np.cos(a/2),np.sin(a/2),0,0]
  ref=rng.uniform(-.0021,.0021,14)
  assert check(origin,q,ref)==n.floor_scene_guard(origin,q,oldheld,oldbounds,oldtracked,ref,.0002,.0002,.002)

def test_dynamic_buffer_conversion_and_failures_are_preserved(args):
 origin,held,bounds,tracked=args;n=NativeDistanceBatch();check=n.prepare_floor_scene_guard(40,held,bounds,tracked,.0002,.0002,.002)
 assert check(origin.tolist(),origin.astype(np.float32),[0]*14)
 for q in [origin[:30],origin.reshape(2,20)]:
  with pytest.raises(ValueError):check(origin,q,np.zeros(14))
 for q in [np.full(40,np.nan),np.full(40,np.inf)]:
  with pytest.raises(ValueError):check(origin,q,np.zeros(14))
 q=origin.copy();q[3]=2;assert not check(origin,q,np.zeros(14))
 with pytest.raises(ValueError):check(origin,origin,np.zeros(13))
 with pytest.raises(ValueError):check(origin,origin,np.full(14,np.nan))
 # Noncontiguous valid views get a pinned contiguous copy per synchronous call.
 interleaved=np.zeros(80);interleaved[::2]=origin;assert check(origin,interleaved[::2],np.zeros(14))

@pytest.mark.parametrize('bad',['ids','bounds','tracking','dimensions'])
def test_malformed_prepared_constants_reject(args,bad):
 origin,held,bounds,tracked=args
 if bad=='ids':held[0]=40
 elif bad=='bounds':bounds[0]=np.nan
 elif bad=='tracking':tracked=np.arange(17)+10
 else:bounds=np.zeros(3)
 with pytest.raises(ValueError):NativeDistanceBatch().prepare_floor_scene_guard(40,held,bounds,tracked,.0002,.0002,.002)

@pytest.fixture(scope='module')
def actual_prepared():
 import json
 from teleop_v2.model import RobotModel,SimulationProfile,PROJECT
 from teleop_v2.planner import CollisionValidator
 model=RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json'))
 validator=CollisionValidator(model)
 origin=np.array(json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos'])
 return model,validator,origin

def test_actual_prepared_guard_contains_all_held_torso_and_steering_axes(actual_prepared):
 model,validator,_=actual_prepared
 expected={int(model.mj.joint(n).qposadr[0])for n in('TwC','BwR','BwL','BwC')}
 assert set(validator.scene_held_qids)==expected

@pytest.mark.parametrize('name',['TwC','BwR','BwL','BwC'])
@pytest.mark.parametrize('direction',[-1,1])
def test_actual_prepared_guard_matches_independent_named_joint_bound(actual_prepared,name,direction):
 model,validator,origin=actual_prepared
 joint=model.mj.joint(name);qindex=int(joint.qposadr[0]);bound=float(model.held_drift_bounds[int(joint.dofadr[0])])
 for fraction in(.99,1.01):
  current=origin.copy();current[qindex]+=direction*bound*fraction
  expected=abs(float(current[qindex]-origin[qindex]))<=bound
  assert validator.scene_native_valid(origin,current)==expected
