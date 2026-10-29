"""Original-time body arming during the successful-grab stamp handoff."""
from dataclasses import replace
import pytest
from teleop_v2.actions import SelectionEvidence,parse_action,encode_action
from teleop_v2.domain import MS
from teleop_v2.body_inputs import BodyInputGate,BodyInputPolicy
from test_body_actions import BodyRig,MOVING,NEUTRAL
from test_domain import POSE

@pytest.mark.parametrize('receipt_offset,withdraw',[(199,False),(200,True),(201,True)])
def test_grab_ack_tracking_handoff_receipt_fences_only_body_arming(receipt_offset,withdraw):
 r=BodyRig();r.gate=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding='direct-stick-robot-relative-v1'),'xr');r.acquire()
 d=r.dispatcher;d.select=lambda side,witness,frame,obs,now:SelectionEvidence(POSE,obs.sequence,frame.reference)
 d.physical_continuity_policy='same_grab_edge_v2';d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.handoff_witness_policy='overlapping_original_true_edges_v1'
 fences=[]
 def fence(channel,now,**kw):fences.append((channel,kw));r.gate.withdraw(channel)
 d.body_fence_handler=fence
 g=r.wire_grab();oldstamp=g.stamp;assert r.send(g).accepted
 old=d._leases['tracking:left'];origin=old.source.earliest_ns;generation=r.s.channels['left'].generation
 r.refresh(origin+201*MS);edge=r.states[('tracking','left')]
 action=replace(r.action('tracking','left',pressed=True,edge_generation=edge[1],edge_source_ns=edge[2]),stamp=oldstamp,source_time_ns=origin+150*MS)
 with d.ingress_batch(lambda:r.now):
  ack=d.dispatch_parsed(parse_action(encode_action(action)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=origin+receipt_offset*MS)
  assert ack.accepted and ack.reason=='physical_continuity'
  assert r.s.channels['left'].grabbed and r.s.channels['left'].generation==generation
  assert bool(fences)==withdraw
  assert r.gate._release==([False,True] if withdraw else [True,True])
  diag=d.body_health_continuity
  assert diag['failed_check']==('receipt_before_expiry' if withdraw else None)
  assert diag['fenced_channel']==('base' if withdraw else None)
  assert diag['raw_deadline_ns']==origin+200*MS and diag['native_received_ns']==origin+receipt_offset*MS
  if withdraw:assert fences[0][1]=={'arming_only':True}
  def update(controls,offset):
   t=r.now+offset;source=r.proof.map(t,t)
   assert r.gate.update(controls,source,r.gate.last_sequence+1,t,context=r.context(),base_ready=True,torso_ready=True,continuity=r.continuity)
   return r.gate.sample(t,context=r.context(),base_ready=True,torso_ready=True,continuity=r.continuity)
  moving=update(MOVING,1);assert moving.base_active is not withdraw and moving.torso_active
  if withdraw:
   update(NEUTRAL,2);assert update(MOVING,3).base_active

@pytest.mark.parametrize('stream',['focus:global','tracking:left','tracking:right'])
@pytest.mark.parametrize('receipt_delta,withdraw',[(-1,False),(0,True),(1,True)])
def test_enable_ack_old_stamp_withdraws_only_affected_body(stream,receipt_delta,withdraw):
 from teleop_v2.actions import ENABLE_HEALTH_POLICY
 from test_enable_actions import OperationRig
 r=OperationRig();d=r.dispatcher
 d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.handoff_witness_policy='overlapping_original_true_edges_v1';d.enable_health_continuity_policy=ENABLE_HEALTH_POLICY
 r.enable();old=d._leases[stream];oldstamp=d._enable_health_handoff[2][stream][0]
 kind,channel=stream.split(':');deadline=old.source.earliest_ns+200*MS;now=deadline+MS
 assert now<d._enable_health_handoff[0]
 r.refresh(now);edge=r.states[(kind,channel)]
 a=replace(r.action(kind,channel,pressed=True,edge_generation=edge[1],edge_source_ns=edge[2]),stamp=oldstamp,source_time_ns=old.source.original+150*MS)
 gate=BodyInputGate(BodyInputPolicy(.2,.4,.02),'xr');gate._release=[True,True];fences=[]
 def fence(channel,t,**kw):fences.append((channel,kw));gate.withdraw(channel)
 d.body_fence_handler=fence
 with d.ingress_batch(lambda:now):
  ack=d.dispatch_parsed(parse_action(encode_action(a)),now,authenticated_participant='operator',proof=r.proof,owned_received_ns=deadline+receipt_delta)
  assert ack.accepted and ack.reason=='enable_health_continuity'
  assert bool(fences)==withdraw
  expected=[False,False] if stream=='focus:global' else ([False,True] if stream=='tracking:left' else [True,False])
  assert gate._release==(expected if withdraw else [True,True])
  diag=d.body_health_continuity
  assert diag['raw_deadline_ns']==deadline and diag['effective_deadline_ns']==deadline
  assert diag['native_received_ns']==deadline+receipt_delta
  assert diag['failed_check']==('receipt_before_expiry' if withdraw else None)
  assert diag['fenced_channel']==(('both' if stream=='focus:global' else ('base' if stream=='tracking:left' else 'torso')) if withdraw else None)
  if withdraw:assert fences[0][1]=={'arming_only':True} and diag['fence_scope']=='body_arming_only'

@pytest.mark.parametrize('stream,channel',[('tracking:left','base'),('focus:global','both')])
def test_original_action_row_records_bounded_health_withdrawal(monkeypatch,stream,channel):
 import json
 from collections import defaultdict
 from types import SimpleNamespace as NS
 import browser_actions
 r=BodyRig();r.gate=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding='direct-stick-robot-relative-v1'),'xr');r.acquire()
 d=r.dispatcher;d.ingress_policy='complete_owned_ingress_before_expiry_v1';d.handoff_witness_policy='overlapping_original_true_edges_v1'
 d.body_fence_handler=lambda channel,now:r.gate.withdraw(channel)
 old=d._leases[stream];r.refresh(old.source.earliest_ns+201*MS);kind,side=stream.split(':');edge=r.states[(kind,side)]
 a=r.action(kind,side,pressed=True,edge_generation=edge[1],edge_source_ns=edge[2]);raw=encode_action(a)
 event=dict(kind='action',participant_id='operator',data=raw,parsed_action=parse_action(raw),received_ns=r.now,control_provenance=dict(policy='owned_native_control_v1'))
 transport=NS(offer_dispatch_ack=lambda ack:True)
 route=NS(transport=transport,take_control_events=lambda:[event],sync_revision=lambda:None)
 owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions);owner.closed=False;owner.runtime=NS(supervisor=r.s);owner.route=route;owner.dispatcher=d;owner.proof=r.proof;owner.rows=[];owner.counts=defaultdict(int);owner.poll_clock=lambda:True
 monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:r.now)
 owner.pump([])
 row=next(row for row in owner.rows if row['kind']=='action');diag=row['body_health_continuity']
 assert diag['stream']==stream and diag['failed_check']=='receipt_before_expiry'
 assert diag['fenced_channel']==channel and diag['fence_scope']=='health_and_body'
 assert diag['raw_deadline_ns']==old.source.earliest_ns+200*MS and diag['native_received_ns']==r.now
 assert len(json.dumps(row))<8192
 d.body_health_continuity=None
 assert row['body_health_continuity']==diag

@pytest.mark.parametrize('runtime_name',['minimal','body'])
def test_stamp_only_body_withdrawal_does_not_abort_modes(runtime_name):
 from types import SimpleNamespace as NS
 from runtime import MinimalRuntime
 from teleop_v2.body_runtime import BodyRuntime
 class Gate:
  def __init__(self):self.withdrawn=[]
  def withdraw(self,channel):self.withdrawn.append(channel)
 def forbidden(*args):raise AssertionError('body-only fence must not abort mode')
 fake=NS(body_inputs=Gate(),collision_recovery=True,_end_collision_recovery=forbidden,
     operations=NS(parking=True,abort=forbidden))
 fn=MinimalRuntime._body_health_loss if runtime_name=='minimal' else BodyRuntime._body_health_loss
 fn(fake,'base',1,arming_only=True)
 assert fake.body_inputs.withdrawn==['base']
