"""Pure policy/fence checks; no plant, GPU, service or packet route."""
import numpy as np
import pytest
from test_domain import Rig, MS
from teleop_v2.domain import SourceTime
from teleop_v2.latency_profile import latency_profile
from teleop_v2.body_physics_record import dtype_for,decode,SCHEMA,WAN_SCHEMA
from teleop_v2.operator_link import NativeOperatorLink,pack
from queue import Queue


def test_explicit_profile_is_immutable_and_local_defaults_do_not_change():
 local=latency_profile();wan=latency_profile('wan-mujoco-v1');wan2=latency_profile('wan-mujoco-v2')
 assert (local.input_ns,local.video_ns,local.operator_status_ns,local.receipt_ms,local.startup_ms,local.held_y_ns,local.feedback_ns,local.collision_ns)==(200*MS,500*MS,250*MS,1000,150,200*MS,250*MS,120*MS)
 assert (wan.input_ns,wan.video_ns,wan.receipt_ms,wan.startup_ms)==(400*MS,1000*MS,1000,2000)
 assert (wan.held_y_ns,wan.feedback_ns,wan.collision_ns)==(200*MS,250*MS,120*MS)
 assert (wan2.input_ns,wan2.video_ns,wan2.receipt_ms,wan2.startup_ms,wan2.held_y_ns,wan2.feedback_ns,wan2.collision_ns,wan2.endpoint_fit_ns)==(500*MS,1000*MS,1000,2000,200*MS,250*MS,120*MS,500*MS)
 with pytest.raises(ValueError):latency_profile('unknown')
 with pytest.raises(Exception):wan.input_ns=10**12

def test_runtime_profile_selection_checks_identity_before_loading_plant():
 from types import SimpleNamespace
 from runtime import MinimalRuntime
 def stop_before_plant():raise RuntimeError('profile_checked_before_plant')
 cfg=SimpleNamespace(latency_profile_name='wan-mujoco-v1',load=stop_before_plant)
 with pytest.raises(ValueError,match='configuration_mismatch'):
  MinimalRuntime(cfg,latency_profile_name='local-v1')
 with pytest.raises(RuntimeError,match='profile_checked_before_plant'):
  MinimalRuntime(cfg,latency_profile_name='wan-mujoco-v1')
 cfg.latency_profile_name='unknown'
 with pytest.raises(ValueError,match='explicit_known_latency_profile_required'):
  MinimalRuntime(cfg)

@pytest.mark.parametrize('profile,age,accepted',[('local-v1',199,True),('local-v1',200,False),('wan-mujoco-v1',399,True),('wan-mujoco-v1',400,False),('wan-mujoco-v2',499,True),('wan-mujoco-v2',500,False)])
def test_original_source_age_has_strict_selected_boundary(profile,age,accepted):
 r=Rig(latency_profile_name=profile);r.acquire()
 source=SourceTime('xr',r.now-age*MS,r.now-age*MS,r.now+MS,original_ns=r.now-age*MS)
 assert r.s.submit_intent(r.intent(source=source),r.now) is accepted

@pytest.mark.parametrize('profile,age,accepted',[('local-v1',500,False),('wan-mujoco-v1',999,True),('wan-mujoco-v1',1000,False),('wan-mujoco-v2',999,True),('wan-mujoco-v2',1000,False)])
def test_original_video_age_selected_boundary_without_refreshed_capture(profile,age,accepted):
 r=Rig(latency_profile_name=profile);r.acquire();frame=r.frame
 r.refresh(r.now+age*MS,frame=False)
 assert r.s.submit_intent(r.intent(frame=frame),r.now) is accepted

def test_later_receipt_cannot_extend_original_proof_and_stop_fences_new_profile():
 r=Rig(latency_profile_name='wan-mujoco-v1');r.acquire()
 expired=SourceTime('xr',r.now-50*MS,r.now-50*MS,r.now-1,original_ns=r.now-50*MS)
 assert not r.s.submit_intent(r.intent(source=expired),r.now)
 r.s.button_b(True,'operator',r.s.session_epoch,r.now)
 assert not r.s.submit_intent(r.intent(sequence=1),r.now)

def test_original_record_schema_explicitly_refuses_wan_budget_under_old_reader():
 row=np.zeros(1,dtype=dtype_for(30,29,23));row['authority'][:,:,2:6]=-1;row['authority'][:,:,6]=-1
 row['authority'][0,0]=[1,1000,1,1,1,5000,300_000_000,0,1];row['clock'][0,0]=b'x'
 raw=row.tobytes()
 with pytest.raises(ValueError,match='body_record_authority'):decode(raw)
 assert decode(raw,schema=WAN_SCHEMA)['authority'][0]['budget_ns']==300_000_000
 with pytest.raises(ValueError,match='schema'):decode(raw,schema='unrecognized')

@pytest.mark.parametrize('profile,age,accepted',[
 ('local-v1',499_999_999,True),('local-v1',500_000_000,False),
 ('wan-mujoco-v1',999_999_999,True),('wan-mujoco-v1',1_000_000_000,False),('wan-mujoco-v2',999_999_999,True),('wan-mujoco-v2',1_000_000_000,False)])
def test_robot_clock_challenge_profile_is_bounded_and_nonrenewable(profile,age,accepted):
 channels={name:Queue(maxsize=8) for name in ('clock_proofs','clock_to_browser','view_feedback')}
 peer=NativeOperatorLink(channels,'xr',latency_profile_name=profile)
 request=pack(dict(kind='request',nonce='n',clock_epoch='xr',local_sent_ns=10))
 assert peer.robot_receive(request,100,sent_ns=101)
 confirm=pack(dict(kind='confirm',nonce='n',clock_epoch='xr',browser_received_ns=20,browser_sent_ns=21))
 assert peer.robot_receive(confirm,101+age) is accepted
 assert not peer.robot_receive(confirm,102+age)

@pytest.mark.parametrize('profile',['wan-mujoco-v1','wan-mujoco-v2'])
def test_native_recovery_applies_200ms_to_every_held_health_source(monkeypatch,profile):
 from types import SimpleNamespace as N
 import native_execution
 from runtime import MinimalRuntime
 now=1_000_000_000;monkeypatch.setattr(native_execution.time,'monotonic_ns',lambda:now)
 rt=object.__new__(MinimalRuntime);rt.latency_profile=latency_profile(profile)
 stamp=N(session_epoch='s',stop_generation=0,config_hash='c',model_hash='m',scene_revision=0)
 def source(age):return SourceTime('xr',now-age,now-age,now+2_000_000_000,original_ns=now-age)
 def cursor(age):return N(source=source(age),pressed=True,stamp=stamp,edge_generation=0,edge_source_ns=1)
 leases={'y:global':cursor(0),'focus:global':cursor(230_000_000),'tracking:left':cursor(0),'tracking:right':cursor(0),'grip:left':cursor(0),'grip:right':cursor(0)}
 obs=N(field_times=(SourceTime('local-monotonic',now,now,now+2_000_000_000),)*3)
 frame=N(reference='frame',valid_until_ns=now+1_000_000_000)
 rt.supervisor=N(owner='owner',session_epoch='s',source_clock_epoch='xr',stop_generation=0,config_hash='c',model_hash='m',scene_revision=0,
                 channels={'left':N(observation=obs),'right':N(observation=obs)},presentation=frame,
                 resolve_capture=lambda _:SourceTime('local-monotonic',now,now,now+2_000_000_000))
 rt.actions=N(_leases=leases,_cursors=leases);rt.collision_recovery=True;rt.recovery_y_edge=(0,1)
 rt.recovery_context=rt._recovery_context();rt.recovery_continuity=rt._continuity()
 execution=object.__new__(native_execution.NativeExecution);execution.rt=rt;execution.sources=[None]*6
 health,_=execution.feedback();assert all(value==0 for value in health)
 rt.collision_recovery=False
 health,_=execution.feedback();assert all(value==now+min(rt.latency_profile.input_ns-230_000_000,250_000_000) for value in health)
 rt.collision_recovery=True;leases['focus:global']=cursor(0);leases['grip:left']=cursor(230_000_000)
 health,_=execution.feedback();assert health[0]==0 and health[1]==now+200_000_000

def test_wan_original_interval_reader_enforces_selected_limit_and_proof():
 from rhoda_readback import interval_checks
 source=dict(original_ns=0,earliest_ns=0,latest_ns=0,proof_expires_ns=1_000_000_000)
 authority=dict(group='left',mode='pursuit',source=source,deadline_ns=400_000_000)
 row=dict(physics_revision=1,original_ns=399_000_000,authority=[authority],operation={'phase':'enabled'},flags={'owner_support_enabled':False},owner_cycle_index=1)
 boundary=[np.array([0,396_000_000,397_000_000,1,399_000_000])]
 checks,_=interval_checks([row],boundary,[],input_lifetime_ns=400_000_000)
 assert checks['every_authorized_interval_original400ms']
 local,_=interval_checks([row],boundary,[])
 assert not local['every_authorized_interval_original200ms']
 authority['deadline_ns']=400_000_001
 checks,_=interval_checks([row],boundary,[],input_lifetime_ns=400_000_000)
 assert not checks['every_authorized_interval_original400ms']
 authority['deadline_ns']=400_000_000
 source['proof_expires_ns']=399_000_000
 checks,_=interval_checks([row],boundary,[],input_lifetime_ns=400_000_000)
 assert not checks['every_authorized_interval_original400ms']
 source['proof_expires_ns']=1_000_000_000
 boundary[0]=np.array([0,397_000_000,398_000_000,1,400_000_000]);row['original_ns']=400_000_000
 checks,_=interval_checks([row],boundary,[],input_lifetime_ns=400_000_000)
 assert not checks['every_authorized_interval_original400ms']

def test_course_config_model_or_source_mismatch_remains_a_failing_check():
 from rhoda_readback import current_course_checks
 # The normal reader combines exact course/config/model/hash identities here.
 checks=current_course_checks({'exact_source_binding':False,'other':True})
 assert checks['exact_source_binding'] is False
 assert not all(checks.values())

@pytest.mark.parametrize('profile,budget',[('local-v1',200_000_000),('wan-mujoco-v1',400_000_000),('wan-mujoco-v2',500_000_000)])
def test_named_enable_health_handoff_uses_selected_original_budget(profile,budget):
 from types import SimpleNamespace as N
 from teleop_v2.actions import ActionDispatcher
 now=1_000_000_000
 def source(age):return SourceTime('xr',now-age,now-age,now+1_000_000_000,original_ns=now-age)
 d=object.__new__(ActionDispatcher);d.supervisor=N(source_clock_epoch='xr',latency_profile=latency_profile(profile))
 d._refresh_enable_health=lambda _:None;d._ingress_batch_active=True
 action=N(action_type='tracking',channel='left',pressed=True,stamp='old',edge_generation=1,edge_source_ns=1)
 lease=N(stamp='old',pressed=True,edge_generation=1,edge_source_ns=1,source=source(budget+50_000_000))
 d._leases={'tracking:left':lease};d._enable_health_handoff=(now+1,(),{'tracking:left':('old','new',1,1)})
 assert not d._enable_health_continuity(action,'new',source(50_000_000),now)
 lease.source=source(budget-1)
 assert d._enable_health_continuity(action,'new',source(50_000_000),now)

@pytest.mark.parametrize('profile,age,accepted',[('local-v1',199,True),('local-v1',200,False),('wan-mujoco-v1',399,True),('wan-mujoco-v1',400,False),('wan-mujoco-v2',499,True),('wan-mujoco-v2',500,False)])
def test_b_stop_removes_permission_even_if_expired_without_renewing_lease(profile,age,accepted):
 from dataclasses import replace
 from test_actions import ActionRig
 r=ActionRig(latency_profile_name=profile)
 action=r.action('b',pressed=True,edge_generation=0,edge_source_ns=r.now-age*MS)
 action=replace(action,source_time_ns=r.now-age*MS)
 ack=r.send(action)
 assert ack.accepted and ack.reason=='stopped' and r.s.stop_latched
 assert ('b:global' in r.dispatcher._leases) is accepted
 if not accepted:assert 'b:global' not in r.dispatcher._cursors

@pytest.mark.parametrize('profile,age,accepted',[('local-v1',199,True),('local-v1',200,False),('wan-mujoco-v1',399,True),('wan-mujoco-v1',400,False),('wan-mujoco-v2',499,True),('wan-mujoco-v2',500,False)])
def test_b_reset_hold_edge_preserves_reset_gates_and_selected_original_age(profile,age,accepted):
 from test_actions import ActionRig
 r=ActionRig(latency_profile_name=profile);r.stop_ready()
 for _ in range(6):
  r.refresh(r.now+100*MS);r.rest();r.heartbeat_inputs();r.state("b",False)
 r.refresh(r.now+MS);r.rest();r.heartbeat_inputs()
 # Arrange already established measured rest/readiness, independently of the tested edge.
 r.dispatcher._reset_eligible_since_ns=r.now-500*MS
 for channel in r.s.channels.values():channel.stationary_since_ns=r.now-500*MS
 ack=r.state('b',True,edge_source=r.now-age*MS)
 assert ack.accepted is accepted
 assert ack.reason==('b_state_applied' if accepted else 'b_edge_expired')
 assert r.s.stop_latched
