"""Owned body handoff: original time, prior authority, and independent loss fences."""
from dataclasses import replace
import pytest
from teleop_v2.actions import parse_action,encode_action,WirePresentation
from teleop_v2.body_inputs import BodyInputGate,BodyInputPolicy
from teleop_v2.domain import MS
from test_body_actions import BodyRig,MOVING


def scenario(*,queued=False,mid=True,receipt_mode='normal',tick=False,explicit=False,stop=False,exception=False,body_expired=False,missing_ack=False,left_late=False,late_ack=False,elapsed_ms=201):
 r=BodyRig();r.gate=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding='direct-stick-robot-relative-v1'),'xr');r.acquire();assert r.sample().base_active
 r.dispatcher.body_fence_handler=lambda channel,now:r.gate.withdraw(channel)
 orig=r.now;r.initial_loss_revision=r.s.input_loss_revision;old=r.dispatcher._leases['tracking:left'].source;r.dispatcher.ingress_policy='complete_owned_ingress_before_expiry_v1';r.dispatcher.handoff_witness_policy='overlapping_original_true_edges_v1'
 r.refresh(orig+elapsed_ms*MS)
 if tick:r.dispatcher.tick(r.now);r.ready=(False,False);r.sample()
 receipt=orig+150*MS if queued else r.now
 if receipt_mode=='none':receipt=None
 if receipt_mode=='equal':receipt=old.earliest_ns+200*MS
 if receipt_mode=='invalid':receipt=r.now+1
 state_source=orig+150*MS if queued else r.now
 if missing_ack:r.dispatcher._acks.pop(('tracking:left',r.dispatcher._leases['tracking:left'].sequence))
 if late_ack:
  key=('tracking:left',r.dispatcher._leases['tracking:left'].sequence);fingerprint,ack=r.dispatcher._acks[key];r.dispatcher._acks[key]=(fingerprint,replace(ack,ack_time_ns=receipt+(0 if late_ack=='equal' else 1)))
 def send(a,received):return r.dispatcher.dispatch_parsed(parse_action(encode_action(a)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=received)
 def state(k,c,pressed=True):
  p=r.states[(k,c)];edge=p[1] if pressed else p[1]+1;edge_source=p[2] if pressed else r.now
  return send(replace(r.action(k,c,pressed=pressed,edge_generation=edge,edge_source_ns=edge_source),source_time_ns=state_source if pressed else r.now),r.now if left_late and k=='tracking' and c=='left' else receipt)
 def movement(expired=False):
  a=r.action('body',presented_frame=WirePresentation(r.ref,r.now,r.now+100*MS),body_controls=MOVING)
  if expired:
   t=r.now-200*MS;a=replace(a,source_time_ns=t,presented_frame=WirePresentation(r.ref,t,t+100*MS))
  return send(a,r.now)
 out=[]
 try:
  with r.dispatcher.ingress_batch(lambda:r.now):
   out.append(state('focus','global'))
   if explicit:out.append(state('tracking','left',False))
   if mid:out.append(movement())
   if exception:raise RuntimeError('fixture exception')
   if not explicit:out.append(state('tracking','left'))
   out.append(state('tracking','right'))
   if stop:out.append(send(r.action('stop'),r.now))
   r.now+=1;out.append(movement(body_expired))
 except RuntimeError:
  assert exception
 # After normal batch, sample uses fixture handler's latest actual ready flags.
 v=r.sample()
 return r,v,out,old


def test_observed_shape_preserves_neutral_only_after_fresh_complete_handoff():
 r,v,acks,_=scenario(queued=True)
 assert acks[1].reason=='body_tracking_handoff_unready'
 assert acks[-1].accepted and v.base_active and v.torso_active

@pytest.mark.parametrize('mid',[True,False])
def test_real_expiry_gap_never_reuses_neutral(mid):
 r,v,_,_=scenario(mid=mid)
 assert not v.base_active and not v.torso_active
 assert r.s.input_loss_revision>0

@pytest.mark.parametrize('mode',['none','equal','invalid'])
def test_invalid_or_boundary_receipt_fails_closed(mode):
 r,v,_,_=scenario(queued=True,receipt_mode=mode)
 assert not v.base_active and not v.torso_active


def test_prior_owner_tick_cannot_revive():
 _,v,_,_=scenario(queued=True,tick=True)
 assert not v.base_active and not v.torso_active


def test_explicit_tracking_false_fences_only_its_channel():
 r,v,acks,_=scenario(queued=True,explicit=True)
 assert acks[-1].accepted and not v.base_active and v.torso_active


def test_stop_and_exception_do_not_allow_motion():
 r,v,_,_=scenario(queued=True,stop=True)
 assert r.s.stop_latched and not v.base_active and not v.torso_active
 r,v,_,_=scenario(queued=True,exception=True)
 assert not r.dispatcher._ingress_batch_active
 assert not r.s.channels['left'].tracked
 # The fixture cached readiness must not be mistaken for runtime final sampling.
 r.gate.sample(r.now,context=r.context(),base_ready=False,torso_ready=False,continuity=r.continuity)
 assert not any(r.gate._active)


def test_expired_fresh_body_is_rejected_not_renewed():
 r,v,acks,_=scenario(queued=True,body_expired=True)
 assert not acks[-1].accepted and acks[-1].reason=='action_expired'
 assert v.source is None or v.source.original<r.now-200*MS


def test_only_late_left_receipt_withdraws_left_channel():
 r,v,_,_=scenario(queued=True,left_late=True)
 assert not v.base_active and v.torso_active


def test_evicted_prior_health_ack_is_fail_closed_only_for_affected_channel():
 r,v,_,_=scenario(queued=True,missing_ack=True)
 assert not v.base_active and v.torso_active


def test_later_admitted_pose_cannot_retroactively_bridge_health_gap():
 from test_pose_state_witness import setup,binding
 r=setup();d=r.dispatcher;d.body_fence_handler=lambda channel,now:None;d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.handoff_witness_policy='overlapping_original_true_edges_v1'
 origin=r.now;old=d._leases['tracking:left'];receipt=origin+210*MS;r.refresh(origin+220*MS)
 i=r.intent(sequence=1,source=r.time(origin+40*MS,epoch='xr'))
 with d.ingress_batch(lambda:r.now):
  assert d.submit_bound_intent(i,binding(r),r.now)
  assert d._lease_source('tracking:left',old,receipt)==i.source
  assert d._lease_source('tracking:left',old,receipt,admitted_before=receipt)==old.source
  p=r.states[('tracking','left')];a=replace(r.action('tracking','left',pressed=True,edge_generation=p[1],edge_source_ns=p[2]),source_time_ns=receipt)
  r.now+=1
  ack=d.dispatch_parsed(parse_action(encode_action(a)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=receipt)
  assert ack.accepted and not r.s.channels['left'].grabbed and r.s.input_loss_revision>0


@pytest.mark.parametrize('ack_time',['equal','after'])
def test_prior_health_owner_admission_at_or_after_receipt_is_rejected(ack_time):
 _,v,_,_=scenario(queued=True,late_ack=ack_time)
 assert not v.base_active and v.torso_active


def test_owned_body_handler_cannot_install_without_loss_fence_callback():
 from teleop_v2.actions import ActionDispatcher
 r=BodyRig()
 with pytest.raises(ValueError,match='owned_body_fence_required'):
  ActionDispatcher(r.s,select=lambda *a:None,body_handler=r.body,ingress_policy='complete_owned_ingress_before_expiry_v1')


def test_explicit_false_and_repress_do_not_reuse_old_neutral():
 r=BodyRig();r.gate=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding='direct-stick-robot-relative-v1'),'xr');r.acquire()
 d=r.dispatcher;d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.body_fence_handler=lambda channel,now:r.gate.withdraw(channel)
 r.refresh(r.now+10*MS);r.heartbeat_inputs();p=r.states[('tracking','left')];r.now+=1
 def send(a):return d.dispatch_parsed(parse_action(encode_action(a)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=r.now)
 with d.ingress_batch(lambda:r.now):
  assert send(r.action('tracking','left',pressed=False,edge_generation=p[1]+1,edge_source_ns=r.now)).accepted
  r.now+=1
  assert send(r.action('tracking','left',pressed=True,edge_generation=p[1]+2,edge_source_ns=r.now)).accepted
  r.now+=1
  ack=send(r.action('body',presented_frame=WirePresentation(r.ref,r.now,r.now+100*MS),body_controls=MOVING))
 assert ack.accepted
 v=r.sample();assert not v.base_active and v.torso_active


@pytest.mark.parametrize('field',['session','scene','stop','clock'])
def test_wrong_authority_identity_cannot_update_body(field):
 r=BodyRig();r.gate=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding='direct-stick-robot-relative-v1'),'xr');r.acquire()
 a=r.body_action(MOVING);old=(r.gate.source,r.gate.controls,tuple(r.gate._active))
 if field=='session':a=replace(a,stamp=replace(a.stamp,session_epoch='retired-session'))
 elif field=='scene':a=replace(a,stamp=replace(a.stamp,scene_revision=a.stamp.scene_revision+1))
 elif field=='stop':a=replace(a,stamp=replace(a.stamp,stop_generation=a.stamp.stop_generation+1))
 else:a=replace(a,clock_epoch='wrong-clock')
 d=r.dispatcher;d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.body_fence_handler=lambda channel,now:r.gate.withdraw(channel)
 with d.ingress_batch(lambda:r.now):
  ack=d.dispatch_parsed(parse_action(encode_action(a)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=r.now)
 assert ack is None or not ack.accepted
 assert old==(r.gate.source,r.gate.controls,tuple(r.gate._active))


def test_fresh_raw_health_needs_no_retrospective_receipt_or_cached_ack():
 r,v,acks,_=scenario(elapsed_ms=150,receipt_mode='none',missing_ack=True)
 assert all(ack.accepted for ack in acks)
 assert v.base_active and v.torso_active
 assert r.s.input_loss_revision==r.initial_loss_revision


def test_fresh_old_health_after_calibration_revision_is_not_a_physical_loss():
 r=BodyRig();r.gate=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding='direct-stick-robot-relative-v1'),'xr');r.acquire()
 d=r.dispatcher;d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.body_fence_handler=lambda channel,now:r.gate.withdraw(channel)
 r.refresh(r.now+10*MS);r.heartbeat_inputs();before=r.s.input_loss_revision
 previous=r.s.calibration_revision;assert r.s.calibrate('operator',r.s.session_epoch,r.now);assert r.s.calibration_revision==previous+1
 r.now+=1;p=r.states[('tracking','left')]
 a=r.action('tracking','left',pressed=True,edge_generation=p[1],edge_source_ns=p[2])
 with d.ingress_batch(lambda:r.now):
  ack=d.dispatch_parsed(parse_action(encode_action(a)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=None)
 assert ack.accepted and r.s.channels['left'].tracked and r.s.input_loss_revision==before
 # Calibration still changes body authority; a held deflection cannot resume.
 r.now+=1;a=r.action('body',presented_frame=WirePresentation(r.ref,r.now,r.now+100*MS),body_controls=MOVING)
 with d.ingress_batch(lambda:r.now):
  # Re-establish current health identity just as ordinary new samples do.
  for kind,channel in (('focus','global'),('tracking','left'),('tracking','right')):
   p=r.states[(kind,channel)];health=r.action(kind,channel,pressed=True,edge_generation=p[1],edge_source_ns=p[2]);assert d.dispatch_parsed(parse_action(encode_action(health)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=None).accepted
  ack=d.dispatch_parsed(parse_action(encode_action(a)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=None)
 assert ack.accepted and not r.sample().base_active


@pytest.mark.parametrize('runtime_class',['minimal','body'])
def test_both_runtime_dispatchers_bind_current_gate_withdrawal(runtime_class):
 from types import SimpleNamespace
 from teleop_v2.body_runtime import BodyRuntime
 from runtime import MinimalRuntime
 r=BodyRig();gate=r.gate
 fn=lambda *args:True
 fake=SimpleNamespace(actions=None,supervisor=r.s,head=SimpleNamespace(accept=fn),accept_body=r.body,
  request_operation=r.operation,profile=SimpleNamespace(raw={'operator_ingress_policy':'complete_owned_ingress_before_expiry_v1'}),
  body_inputs=gate,_body_health_loss=lambda channel,now:fake.body_inputs.withdraw(channel),_observe_recovery_y=fn,_begin_grab=fn,_final_transaction=fn)
 method=MinimalRuntime.dispatcher if runtime_class=='minimal' else BodyRuntime.dispatcher
 dispatch=method(fake,lambda *args:None)
 other=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding='direct-stick-robot-relative-v1'),'xr');other._release=[True,True]
 fake.body_inputs=other;dispatch.body_fence_handler('base',r.now)
 assert other._release==[False,True]


def test_pose_admitted_at_receipt_cannot_bridge_raw_expiry():
 from test_pose_state_witness import setup,binding
 r=setup();d=r.dispatcher;d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.handoff_witness_policy='overlapping_original_true_edges_v1'
 origin=r.now;old=d._leases['tracking:left'];r.refresh(origin+190*MS)
 intent=r.intent(sequence=1,source=r.time(origin+40*MS,epoch='xr'))
 assert d.submit_bound_intent(intent,binding(r),r.now)
 assert d._lease_source('tracking:left',old,r.now)==intent.source
 assert d._lease_source('tracking:left',old,r.now,admitted_before=r.now)==old.source
