"""Owned native constants preserve every pair and reject malformed identity/state."""
import json,time
from pathlib import Path
from dataclasses import replace
import mujoco
import numpy as np
import pytest
from teleop_v2.distance_batch import OwnedBodySpatialBox
from teleop_v2.body_geometry import BodyGeometry
from teleop_v2.model import PROJECT,SimulationProfile
from test_body_geometry import body
from test_body_groups import rig,inputs
from test_body_runtime import configuration

@pytest.fixture(scope='module')
def owned(body):
 g,q=body
 result=OwnedBodySpatialBox(g.native,g.model.mj,g.qids,g.first,g.second,g.required,g.levers,
  model_identity=g.model.identity,geometry_identity=g.proof_identity)
 yield result
 result.close()

def call(owned,g,q,centre=None,radius=None,**kw):
 return owned.box(kw.pop('model',g.model.mj),kw.pop('data',g.scratch),q,
  q[g.qids]if centre is None else centre,np.zeros(20)if radius is None else radius,
  model_identity=kw.pop('model_identity',g.model.identity),
  geometry_identity=kw.pop('geometry_identity',g.proof_identity),**kw)

@pytest.mark.parametrize('amplitude',[0.,.002,.005,.015])
def test_exact_all_pair_full_box_result_matches_default(body,owned,amplitude):
 g,q=body;r=np.full(20,amplitude);r[16]=amplitude/4
 expected=g.native.body_spatial_box(g.model.mj,g.scratch,q,g.qids,g.first,g.second,g.required,g.levers,q[g.qids],r)
 assert call(owned,g,q,radius=r)==expected

@pytest.mark.parametrize('damage',['qids_shape','qids_float','qids_duplicate','qids_negative','qids_range',
 'first_shape','first_float','first_negative','first_range','second_shape','second_negative','base_shape',
 'base_negative','base_nan','base_infinite','base_complex','base_bool','levers_shape','levers_negative',
 'levers_nan','levers_infinite'])
def test_bad_creation_never_constructs_a_cache(body,damage):
 g,q=body;values={n:getattr(g,n).copy()for n in('qids','first','second','required','levers')}
 if damage=='qids_shape':values['qids']=values['qids'][:-1]
 elif damage=='qids_float':values['qids']=values['qids'].astype(float)+.1
 elif damage=='qids_duplicate':values['qids'][1]=values['qids'][0]
 elif damage=='qids_negative':values['qids'][0]=-1
 elif damage=='qids_range':values['qids'][0]=g.model.mj.nq
 elif damage=='first_shape':values['first']=values['first'][:-1]
 elif damage=='first_float':values['first']=values['first'].astype(float)+.1
 elif damage=='first_negative':values['first'][0]=-1
 elif damage=='first_range':values['first'][0]=g.model.mj.ngeom
 elif damage=='second_shape':values['second']=values['second'][:-1]
 elif damage=='second_negative':values['second'][0]=-1
 elif damage=='base_shape':values['required']=values['required'][:-1]
 elif damage=='base_negative':values['required'][0]=-.001
 elif damage=='base_nan':values['required'][0]=np.nan
 elif damage=='base_infinite':values['required'][0]=np.inf
 elif damage=='base_complex':values['required']=values['required'].astype(complex)+1j
 elif damage=='base_bool':values['required']=values['required'].astype(bool)
 elif damage=='levers_shape':values['levers']=values['levers'][:,:-1]
 elif damage=='levers_negative':values['levers'][0,0]=-.001
 elif damage=='levers_nan':values['levers'][0,0]=np.nan
 elif damage=='levers_infinite':values['levers'][0,0]=np.inf
 with pytest.raises(ValueError):
  OwnedBodySpatialBox(g.native,g.model.mj,values['qids'],values['first'],values['second'],
   values['required'],values['levers'],model_identity=g.model.identity,geometry_identity=g.proof_identity)

def test_mutating_every_python_source_buffer_cannot_change_owned_native_constants(body):
 g,q=body;values=[getattr(g,n).copy()for n in('qids','first','second','required','levers')]
 o=OwnedBodySpatialBox(g.native,g.model.mj,*values,model_identity=g.model.identity,geometry_identity=g.proof_identity)
 try:
  before=call(o,g,q)
  for a in values:a.fill(-100)
  assert call(o,g,q)==before
 finally:o.close()
 with pytest.raises(ValueError):call(o,g,q)
 o.close()

@pytest.mark.parametrize('field,value',[('model_identity','0'*64),('geometry_identity','1'*64),
 ('model_identity','bad'),('geometry_identity',None)])
def test_wrong_identity_never_uses_an_old_prepared_object(body,owned,field,value):
 g,q=body
 with pytest.raises(ValueError):call(owned,g,q,**{field:value})

def test_foreign_model_and_foreign_model_data_never_call_prepared_kernel(body,owned):
 g,q=body
 other=mujoco.MjModel.from_xml_string('<mujoco><worldbody/></mujoco>')
 with pytest.raises(ValueError):call(owned,g,q,model=other)
 with pytest.raises(ValueError):call(owned,g,q,data=mujoco.MjData(other))

@pytest.mark.parametrize('damage',['origin_shape','origin_nan','origin_infinite','origin_quaternion',
 'centre_shape','centre_nan','radius_shape','radius_negative','radius_infinite','centre_complex',
 'deadline_zero','deadline_negative','deadline_bool','deadline_large'])
def test_dynamic_state_and_original_deadlines_remain_checked(body,owned,damage):
 g,origin=body;q=origin.copy();centre=q[g.qids].copy();r=np.zeros(20);kw={}
 if damage=='origin_shape':q=q[:-1]
 elif damage=='origin_nan':q[7]=np.nan
 elif damage=='origin_infinite':q[7]=np.inf
 elif damage=='origin_quaternion':q[3:7]=0.
 elif damage=='centre_shape':centre=centre[:-1]
 elif damage=='centre_nan':centre[0]=np.nan
 elif damage=='radius_shape':r=r[:-1]
 elif damage=='radius_negative':r[0]=-.001
 elif damage=='radius_infinite':r[0]=np.inf
 elif damage=='centre_complex':centre=centre.astype(complex)+1j
 elif damage=='deadline_zero':kw['deadline_ns']=0
 elif damage=='deadline_negative':kw['deadline_ns']=-1
 elif damage=='deadline_bool':kw['deadline_ns']=True
 elif damage=='deadline_large':kw['deadline_ns']=2**63
 with pytest.raises(ValueError):call(owned,g,q,centre=centre,radius=r,**kw)

def test_expired_proof_stays_exhausted_and_cannot_accept(body,owned):
 g,q=body
 result=call(owned,g,q,deadline_ns=time.monotonic_ns()-1)
 assert not result[0]and result[2]==0 and result[3]['exhausted']

def test_geometry_default_and_optional_policy_have_exact_same_proof_identity_and_pair_contract(body):
 g,q=body
 prepared=BodyGeometry(g.model,native_box_policy='owned_immutable_constants_v1')
 try:
  assert g.native_box_policy=='checked_per_call_v1'and g.owned_native is None
  assert prepared.owned_native is not None and prepared.proof_identity==g.proof_identity
  assert prepared.box(q,q[g.qids],np.full(20,.002))==g.box(q,q[g.qids],np.full(20,.002))
  with pytest.raises(ValueError):BodyGeometry(g.model,native_box_policy='unselected')
 finally:prepared.owned_native.close()

def test_profile_choice_is_explicit_and40ms_only(tmp_path):
 raw=json.loads((PROJECT/'profiles/normal-teleop-owner40-continuity-v1-prospective.json').read_text())
 raw['body_geometry_native_policy']='owned_immutable_constants_v1'
 p=tmp_path/'p.json';p.write_text(json.dumps(raw))
 assert SimulationProfile.load(p).raw['body_geometry_native_policy']=='owned_immutable_constants_v1'
 raw['body_geometry_native_policy']='assume_valid';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)
 raw['body_geometry_native_policy']='owned_immutable_constants_v1';raw['executor_period_s']=.03
 raw.pop('candidate_idle_poll_policy',None);raw.pop('candidate_idle_poll_interval_ns',None);p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)

@pytest.fixture(scope='module')
def collision_fixture():
 from teleop_v2.distance_batch import NativeDistanceBatch
 import hashlib
 bodies=''.join('<body><inertial pos="0 0 0" mass=".1" diaginertia=".001 .001 .001"/><joint type="slide" axis="1 0 0" range="-1 1"/>'for _ in range(20))
 xml='<mujoco><worldbody><geom type="sphere" size=".05" pos="1.2 0 0"/><body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia=".01 .01 .01"/>'+bodies+'<geom type="sphere" size=".05" pos="1 0 0"/>'+'</body>'*21+'</worldbody></mujoco>'
 model=mujoco.MjModel.from_xml_string(xml);native=NativeDistanceBatch();q=np.zeros(model.nq);q[3]=1.
 modelid=hashlib.sha256(xml.encode()).hexdigest();geometryid=hashlib.sha256((modelid+':twenty-axis-box').encode()).hexdigest()
 o=OwnedBodySpatialBox(native,model,np.arange(7,27),np.array([0]),np.array([1]),np.array([.01]),np.ones((1,20)),model_identity=modelid,geometry_identity=geometryid)
 yield model,native,q,o,modelid,geometryid
 o.close()

@pytest.mark.parametrize('axis',[0,13,16,17,18,19])
def test_owned_constants_keep_collision_hidden_inside_each_added_axis(collision_fixture,axis):
 model,native,q,o,mid,gid=collision_fixture;r=np.zeros(20);r[axis]=.4
 data=mujoco.MjData(model)
 for offset in(-.4,0.,.4):
  data.qpos[:]=q;data.qpos[7+axis]=offset;mujoco.mj_kinematics(model,data)
  assert mujoco.mj_geomDistance(model,data,0,1,.5,None)>=.01
 actual=o.box(model,data,q,np.zeros(20),r,model_identity=mid,geometry_identity=gid)
 expected=native.body_spatial_box(model,data,q,np.arange(7,27),np.array([0]),np.array([1]),np.array([.01]),np.ones((1,20)),np.zeros(20),r)
 assert actual==expected and not actual[0]and actual[3]['point_failure_pair']==[0,1]

@pytest.mark.parametrize('modelid,geometryid',[(None,'a'*64),('a'*63,'b'*64),('g'*64,'b'*64),('a'*64,'Bad')])
def test_malformed_creation_identity_is_rejected_before_native_allocation(body,modelid,geometryid):
 g,q=body
 with pytest.raises(ValueError):
  OwnedBodySpatialBox(g.native,g.model.mj,g.qids,g.first,g.second,g.required,g.levers,
   model_identity=modelid,geometry_identity=geometryid)

def test_complete_mixed_plan_and_each_original_expiry_match_legacy_geometry(rig):
 from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
 from teleop_v2.body_references import BodyReferences
 from teleop_v2.body_polynomial_codec import encode
 from dataclasses import fields
 single,plant,p,q,initial,_=rig;p=replace(p,executor_period_s=.04)
 new=BodyGeometry(single.geometry.model,native_box_policy='owned_immutable_constants_v1')
 refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000;snapshot=refs.snapshot(now,0.)
 targets={'left':GroupTarget('position',tuple(float(x)for x in initial.position[:7]+[.02,0,0,0,0,0,0]),.12),
  'right':GroupTarget('position',tuple(float(x)for x in initial.position[7:14]+[.02,0,0,0,0,0,0]),.12),
  'head':GroupTarget('position',tuple(float(x)for x in initial.position[14:16]+[.1,-.1]),.12),
  'torso':GroupTarget('velocity',(.01,),.12)}
 results=[]
 try:
  for geometry in(single.geometry,new):
   planner=BodyBatchPlanner(geometry,p,search_policy='arm_two_cycle_head_half_body_full_v1')
   plans=planner.propose(dict(snapshot.contexts),targets,q,submitted_ns=now,delay_s=0.,
    deadline_ns=time.monotonic_ns()+500_000_000)
   assert plans and all(x.certificate.accepted for x in plans)
   results.append(plans)
  old,plans=results
  assert encode(old[0].complete_body)==encode(plans[0].complete_body)
  for f in fields(old[0].certificate):
   if f.name=='elapsed_ns':continue
   a,b=getattr(old[0].certificate,f.name),getattr(plans[0].certificate,f.name)
   assert np.array_equal(a,b)if isinstance(a,np.ndarray)else a==b
  path=plans[0].complete_body;end=path.sample(path.duration)
  assert len(end.position)==20 and max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
  _,_,velocity,acceleration,jerk=path.extrema()
  assert np.all(velocity<=p.array('velocity')+1e-9)
  assert np.all(acceleration<=p.reference_acceleration+1e-9)and np.all(jerk<=p.reference_jerk+1e-9)
  deadlines={x.group:now+20_000_000 for x in plans}
  assert refs.commit_many(plans,snapshot,now,deadlines)
  for i in range(11):refs.advance(now+(i+1)*2_000_000)
  assert all(refs.mode(x.group)!='pursuit'and refs.deadline(x.group)==deadlines[x.group]for x in plans)
 finally:new.owned_native.close()

def test_configuration_selects_owned_geometry_only_from_exact_opt_in_profile(tmp_path,configuration):
 import hashlib
 from teleop_v2.model import RobotModel
 raw=json.loads((PROJECT/'profiles/normal-teleop-owner40-continuity-v1-prospective.json').read_text())
 raw['body_geometry_native_policy']='owned_immutable_constants_v1'
 p=tmp_path/'owned.json';p.write_text(json.dumps(raw))
 body_path=PROJECT/'profiles/body-motion-owner40-v070-prospective.json'
 files=((str(p),hashlib.sha256(p.read_bytes()).hexdigest()),
  (str(body_path),hashlib.sha256(body_path.read_bytes()).hexdigest()),configuration.files[2])
 selected=replace(configuration,files=files,arm_control_policy='ik_position_v1',scheduling_policy='end_cycle_complete_batch_v1',park_activation_cycles=4)
 arm,_,_,_=selected.load()
 model=RobotModel(profile=arm);geometry=selected.geometry(model)
 try:
  assert geometry.native_box_policy=='owned_immutable_constants_v1'and geometry.owned_native is not None
  assert selected.identity!=configuration.identity
 finally:geometry.owned_native.close()
