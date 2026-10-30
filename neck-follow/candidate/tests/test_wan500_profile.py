"""Strict v2 source, record and interval fences; no GPU or live services."""
import json,pickle
import numpy as np
import pytest
from test_domain import Rig
from teleop_v2.domain import SourceTime
from teleop_v2.body_physics_record import SCHEMA,WAN_SCHEMA,decode,dtype_for
from teleop_v2.latency_profile import latency_profile

@pytest.mark.parametrize('age,allowed',[(499_999_999,True),(500_000_000,False)])
def test_original_input_expiry_one_nanosecond_boundary(age,allowed):
 r=Rig(latency_profile_name='wan-mujoco-v2');r.acquire()
 source=SourceTime('xr',r.now-age,r.now-age,r.now+1_000_000_000,original_ns=r.now-age)
 assert r.s.submit_intent(r.intent(source=source),r.now) is allowed


def test_previous_actual_conservative_gap_only_changes_with_selected_budget():
 old=SourceTime('xr',2683914195016910,2683914404291414,2683915000000000,9133000000)
 current=SourceTime('xr',2683914261221910,2683914470486414,2683915000000000,9199200000)
 from teleop_v2.actions import ActionDispatcher
 native=2683914596549996;dispatch=2683914600594292
 assert not (native<old.earliest_ns+latency_profile('wan-mujoco-v1').input_ns)
 assert native<old.earliest_ns+latency_profile('wan-mujoco-v2').input_ns
 assert old.upper_age(dispatch)>=latency_profile('wan-mujoco-v1').input_ns
 assert old.upper_age(dispatch)<latency_profile('wan-mujoco-v2').input_ns
 assert ActionDispatcher._original_sources_overlap(old,current,'xr',500_000_000)
 assert old.original==9133000000 and current.original==9199200000


def bodyrow(budget):
 row=np.zeros(1,dtype=dtype_for(30,29,23));row['authority'][:,:,2:6]=-1;row['authority'][:,:,6]=-1
 row['authority'][0,0]=[1,500_000_000,1,1,1,1_000_000_000,budget,0,1];row['clock'][0,0]=b'x'
 return row.tobytes()


def test_same_binary_layout_requires_explicit_v2_and_enforces_budget():
 raw=bodyrow(499_999_999)
 with pytest.raises(ValueError,match='body_record_authority'):decode(raw,schema=WAN_SCHEMA)
 with pytest.raises(ValueError,match='body_record_authority'):decode(raw,schema=WAN_SCHEMA,latency_profile_name='wan-mujoco-v1')
 assert decode(raw,schema=WAN_SCHEMA,latency_profile_name='wan-mujoco-v2')['authority'][0]['budget_ns']==499_999_999
 with pytest.raises(ValueError,match='body_record_authority'):decode(bodyrow(500_000_001),schema=WAN_SCHEMA,latency_profile_name='wan-mujoco-v2')
 for schema,name in [(SCHEMA,'wan-mujoco-v2'),(WAN_SCHEMA,'local-v1')]:
  with pytest.raises(ValueError,match='profile_schema'):decode(raw,schema=schema,latency_profile_name=name)
 with pytest.raises(ValueError):decode(raw,schema=WAN_SCHEMA,latency_profile_name='unknown')


def fixture_records(monkeypatch,tmp_path,profile,budget,encoding=WAN_SCHEMA,raw=None):
 from teleop_v2 import stream_recording
 from rhoda_readback import load_originals
 descriptors=[dict(stream=1,name='complete-body-physics-substeps',metadata=dict(encoding=encoding,latency_profile=profile,input_lifetime_ns=budget)),dict(stream=2,name='minimal-cycle-complete',metadata={})]
 rows=[(1,0,pickle.dumps(descriptors[0])),(2,0,pickle.dumps(descriptors[1])),(3,1,raw or bodyrow(300_000_000)),(4,2,pickle.dumps({}))]
 monkeypatch.setattr(stream_recording,'read_records',lambda _dir:iter(rows))
 folder=tmp_path/'originals';folder.mkdir(exist_ok=True)
 (folder/'producer-result.json').write_text(json.dumps(dict(dropped=0,drained=True,offered=4,published=4,consumed=4,written=4)))
 (folder/'writer-result.json').write_text(json.dumps(dict(error=None,records=4,last_sequence=4)))
 return load_originals


def test_reader_metadata_binds_name_and_lifetime_even_when_layout_identical(monkeypatch,tmp_path):
 load=fixture_records(monkeypatch,tmp_path,'wan-mujoco-v2',500_000_000,raw=bodyrow(499_999_999))
 samples,*_=load(tmp_path,latency_profile_name='wan-mujoco-v2');assert samples[0]['authority'][0]['budget_ns']==499_999_999
 with pytest.raises(ValueError,match='policy_mismatch'):load(tmp_path,latency_profile_name='wan-mujoco-v1')
 with pytest.raises(ValueError,match='schema_mismatch'):load(tmp_path,latency_profile_name='local-v1')
 load=fixture_records(monkeypatch,tmp_path,'wan-mujoco-v2',400_000_000)
 with pytest.raises(ValueError,match='policy_mismatch'):load(tmp_path,latency_profile_name='wan-mujoco-v2')
 load=fixture_records(monkeypatch,tmp_path,'wan-mujoco-v1',400_000_000,raw=bodyrow(499_999_999))
 with pytest.raises(ValueError,match='body_record_authority'):load(tmp_path,latency_profile_name='wan-mujoco-v1')


def test_each_native_interval_retains_original_500ms_and_proof():
 from rhoda_readback import interval_checks
 source=dict(original_ns=0,earliest_ns=0,latest_ns=0,proof_expires_ns=1_000_000_000)
 authority=dict(group='left',mode='pursuit',source=source,deadline_ns=500_000_000)
 row=dict(physics_revision=1,original_ns=499_999_999,authority=[authority],operation={'phase':'enabled'},flags={'owner_support_enabled':False},owner_cycle_index=1)
 boundary=[np.array([0,497_000_000,497_999_999,1,499_999_999])]
 checks,_=interval_checks([row],boundary,[],input_lifetime_ns=500_000_000);assert checks['every_authorized_interval_original500ms']
 boundary[0]=np.array([0,497_000_000,498_000_000,1,500_000_000]);row['original_ns']=500_000_000
 checks,_=interval_checks([row],boundary,[],input_lifetime_ns=500_000_000);assert not checks['every_authorized_interval_original500ms']
 source['proof_expires_ns']=499_000_000;boundary[0]=np.array([0,496_000_000,497_000_000,1,499_000_000]);row['original_ns']=499_000_000
 checks,_=interval_checks([row],boundary,[],input_lifetime_ns=500_000_000);assert not checks['every_authorized_interval_original500ms']


def test_record_writer_emits_exact_named_profile_and_lifetime_metadata():
 from types import SimpleNamespace as N
 from records import StreamMinimalPhysics
 class Recorder:
  def __init__(self):self.rows=[]
  def stream(self,name,metadata):self.rows.append((name,metadata));return name
 for name,expected,lifetime in [('local-v1',SCHEMA,None),('wan-mujoco-v1',WAN_SCHEMA,400_000_000),('wan-mujoco-v2',WAN_SCHEMA,500_000_000)]:
  model=N(mj=N(nq=30,nv=29,nu=23),identity='m');config=N(motion_policy='rhoda_joint_collision_live_swerve_v1',identity='c')
  runtime=N(model=model,configuration=config,latency_profile=latency_profile(name));recorder=Recorder();StreamMinimalPhysics(runtime,recorder)
  meta=recorder.rows[0][1];assert meta['encoding']==expected
  if lifetime is None:assert 'latency_profile' not in meta and 'input_lifetime_ns' not in meta
  else:assert (meta['latency_profile'],meta['input_lifetime_ns'])==(name,lifetime)


def test_configuration_identity_binds_each_explicit_latency_profile():
 from types import SimpleNamespace as N
 from runtime import MinimalConfiguration
 base=N(identity='base-identity')
 ids=[MinimalConfiguration(base,name).identity for name in ('local-v1','wan-mujoco-v1','wan-mujoco-v2')]
 assert len(set(ids))==3


def test_reference_and_native_constructor_whitelists_accept_only_selected_budgets():
 from pathlib import Path
 from types import SimpleNamespace as N
 from dataclasses import replace
 from teleop_v2.body_limits import BodyMotionProfile
 from teleop_v2.body_dynamics import DynamicsLimits
 from teleop_v2.motion import JointState
 from teleop_v2.target_references import TargetBodyReferences,TargetWheelReferences
 from native_driver.sdk import Driver
 root=Path(__file__).resolve().parents[1]/'profiles'
 body=BodyMotionProfile.load(root/'body-motion-owner40-v070-prospective.json')
 wheels=DynamicsLimits.load(root/'body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json').wheels
 for lifetime in (200_000_000,400_000_000,500_000_000):
  b=TargetBodyReferences(JointState.create(np.zeros(20)),body,input_lifetime_ns=lifetime)
  b.replace('head',[0.,.1],1_000_000_000+lifetime,1_000_000_000)
  assert b.deadline('head')==1_000_000_000+lifetime
  for policy in ('proportional_twist_v1','independent_axis_v1'):
   w=TargetWheelReferences(JointState.create(np.zeros(3)),replace(wheels,brake_policy=policy),input_lifetime_ns=lifetime)
   w.replace([.1,.1,.1],1_000_000_000+lifetime,1_000_000_000)
   assert w.reference.input_lifetime_ns==lifetime and w.reference.deadline_ns==1_000_000_000+lifetime
 class Validated:
  def validate(self):raise RuntimeError('constructor_passed_profile_validation')
 for lifetime in (200_000_000,400_000_000,500_000_000):
  with pytest.raises(RuntimeError,match='constructor_passed_profile_validation'):Driver(N(observed_stages=Validated()),collision=False,input_lifetime_ns=lifetime)
 with pytest.raises(ValueError,match='input_lifetime'):Driver(None,input_lifetime_ns=500_000_001)
