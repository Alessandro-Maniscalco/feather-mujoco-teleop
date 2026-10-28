"""Whole-box pair obligations, hidden collisions and production oracle parity."""
import json,time,itertools
import mujoco,numpy as np,pytest
from teleop_v2.distance_batch import NativeDistanceBatch
from teleop_v2.model import SimulationProfile,RobotModel,PROJECT
from teleop_v2.planner import CollisionValidator

POLICY='factorized_pair_cartesian_v1'

def test_prospective_profile_changes_only_proof_structure_and_identity():
 old=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-prospective.json')
 new=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json')
 assert {k for k in old.raw.keys()|new.raw.keys()if old.raw.get(k)!=new.raw.get(k)}=={'identity','arm_spatial_partition_policy'}

def scene(hidden_collision=False):
 bodies=[]
 for i in range(16):
  position='2 0 0' if i==0 else '8 0 0.7' if i==1 and hidden_collision else '8 0 0' if i==1 else '14 0 0'if i==2 else f'{20+i} 0 0'
  axis='0 1 0'if i==0 else'0 0 1'
  bodies.append(f'<body pos="{position}"><joint type="slide" axis="{axis}"/><geom name="moving{i}" type="sphere" size="0.1" mass="1"/></body>')
 model=mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom name="fixed0" type="sphere" size="0.1"/><geom name="fixed1" type="sphere" size="0.1" pos="6 0 0"/><geom name="fixed2" type="sphere" size="0.1" pos="12 0 0"/>'+''.join(bodies)+'</worldbody></mujoco>')
 if hidden_collision:model.geom_pos[model.geom('fixed1').id]=[8,0,0]
 data=mujoco.MjData(model);origin=np.zeros(16);centre=np.zeros(16);radius=np.r_[8.,8.,8.,np.zeros(13)]
 first=np.array([model.geom(f'fixed{i}').id for i in range(3)]);second=np.array([model.geom(f'moving{i}').id for i in range(3)]);base=np.full(3,.05);levers=np.zeros((3,16));levers[0,0]=levers[1,1]=levers[2,2]=1.
 return model,data,origin,np.arange(16),first,second,base,levers,centre,radius

@pytest.mark.parametrize('reverse',[False,True])
def test_factored_conjunction_covers_independent_full_boxes_without_product_tree(reverse):
 native=NativeDistanceBatch();args=list(scene())
 if reverse:
  for i in(4,5,6,7):args[i]=np.ascontiguousarray(args[i][::-1])
 old=native.spatial_box(*args);new=native.spatial_box(*args,policy=POLICY)
 assert old[0]and new[0]and old[1]>=0 and new[1]>=0
 assert new[3]['cells']<old[3]['cells']
 # Independent distance oracle spans all three axes, including extrema.
 m,d=args[:2]
 for values in itertools.product(np.linspace(-8,8,9),repeat=3):
  d.qpos[:3]=values;mujoco.mj_kinematics(m,d)
  for first,second in zip(args[4],args[5]):assert mujoco.mj_geomDistance(m,d,int(first),int(second),10,None)>=.05

@pytest.mark.parametrize('reverse',[False,True])
def test_collision_hidden_inside_one_pair_box_cannot_be_dropped(reverse):
 native=NativeDistanceBatch();args=list(scene(True))
 if reverse:
  for i in(4,5,6,7):args[i]=np.ascontiguousarray(args[i][::-1])
 old=native.spatial_box(*args);new=native.spatial_box(*args,policy=POLICY)
 assert not old[0]and not new[0]
 assert 'point_failure_pair'in new[3]and new[1]<0

def test_single_pair_preserves_original_tree_and_original_expired_deadline():
 native=NativeDistanceBatch();args=list(scene())
 for i in(4,5,6,7):args[i]=np.ascontiguousarray(args[i][:1])
 old=native.spatial_box(*args);new=native.spatial_box(*args,policy=POLICY)
 assert old[:3]==new[:3]and old[3]['cells']==new[3]['cells']
 stopped=native.spatial_box(*args,deadline_ns=1,policy=POLICY)
 assert not stopped[0]and stopped[3]['exhausted']and stopped[3]['cells']==0

@pytest.mark.parametrize('bad',['unbounded','sampled',True,256])
def test_unqualified_policy_rejects(bad):
 with pytest.raises(ValueError,match='qualified_spatial_partition'):NativeDistanceBatch().spatial_box(*scene(),policy=bad)

@pytest.mark.parametrize('field',[2,6,7,8,9])
def test_nonfinite_or_negative_proof_input_rejects(field):
 args=list(scene());args[field]=args[field].copy();args[field].flat[0]=np.nan
 with pytest.raises(ValueError,match='invalid_native_spatial_box'):NativeDistanceBatch().spatial_box(*args,policy=POLICY)

@pytest.mark.parametrize('bad',[None,'sampled',False])
def test_profile_rejects_implicit_or_unqualified_selection(tmp_path,bad):
 raw=json.loads((PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json').read_text());raw['arm_spatial_partition_policy']=bad
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='qualified_neck_spatial'):SimulationProfile.load(p)

@pytest.mark.parametrize('seed',range(3))
def test_real_robot_full_box_matches_independent_python_cartesian_oracle(seed):
 model=RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json'));v=CollisionValidator(model);g=v.neck_geometry
 initial=json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos']
 q=np.array(initial);rng=np.random.default_rng(seed);position=q[model.qpos_ids]+rng.uniform(-.002,.002,14);radius=np.full(14,.003)
 g.deadline_ns=time.monotonic_ns()+2_000_000_000;actual=g.refine_arm_box(q,position,radius)
 g.deadline_ns=time.monotonic_ns()+2_000_000_000;expected=g._refine_arm_box_python(q,position,radius)
 assert actual[0]==expected[0]
 if actual[0]:assert actual[1]>=0 and expected[1]>=0
