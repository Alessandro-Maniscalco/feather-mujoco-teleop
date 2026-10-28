"""R16 original receipt/expiry replay and bounded production owner delivery."""
from pathlib import Path
from types import SimpleNamespace
from queue import Queue,Empty
from dataclasses import replace
import json,threading,time
import pytest
import test_pose_handoff_authority as prior
from teleop_v2.transport import ClockProof,decode_intent,to_domain_intent,ParsedIntent
from teleop_v2.loopback import LoopbackTransport
from native_route import NativeRoute
from session_data import SessionData
FIX=Path(__file__).parent/'fixtures/r16-before-physics-input-v1.json'
POLICY='overlapping_original_true_edges_v1'

def seed(monkeypatch):
 monkeypatch.setattr(prior,'FIX',FIX)
 return prior.original_seed()

def submit(s,d,row,now,proof=None):
 x=row['original'];w=decode_intent(bytes.fromhex(x['raw_hex']));i=to_domain_intent(w,ClockProof(**(proof or row['proof'])),now,expected_robot_id=s.robot_id,authenticated_participant=s.owner)
 return d.submit_bound_intent(i,w.state_binding,now)

def test_exact_original_receipt_precedes_expiry_but_old_physics_fences_before_owner(monkeypatch):
 f,s,d,observe=seed(monkeypatch);left,right=f['events'];assert submit(s,d,left,left['original']['received_ns'])
 r=f['previous_witnesses']['right'];w=decode_intent(bytes.fromhex(r['original']['raw_hex']));src=ClockProof(**r['proof']).map(w.source_time_ns,r['original']['received_ns']);expiry=src.earliest_ns+200_000_000
 receipt=next(r['received_ns']for r in f['native']if r['channel']=='right'and r['sequence']==623)
 assert expiry==2122238432718999 and expiry-receipt==17_342_991
 for row in f['physics_after_seed']:
  if row['original_ns']<=left['original']['received_ns']:continue
  observe(row['original_ns']);d.tick(row['original_ns']);s.tick(row['original_ns'])
  if row['context'][-1]==4:break
 assert s.channels['left'].grabbed and s.channels['right'].generation==4
 assert not submit(s,d,right,right['original']['received_ns'])
 assert s.events[-1].reason=='physical_state_binding'

@pytest.mark.parametrize('fault',[None,'prior_physics_expiry','stop','release','tracking_false','focus_false','clock_loss','scene','expired_source','expired_proof','malformed','no_pose','replay'])
def test_original623_processed_between_quanta_preserves_only_unfenced_authority(monkeypatch,fault):
 f,s,d,observe=seed(monkeypatch);left,right=f['events'];assert submit(s,d,left,left['original']['received_ns'])
 receipt=2122238415376008;decision=2122238415992472
 assert receipt<decision<2122238432718999
 assert f['available_proof_received_ns']<receipt and f['available_proof_at_native_receipt']['established_ns']<=f['available_proof_received_ns']
 observe(decision)
 if fault=='prior_physics_expiry':d.tick(2122238434299574);decision=2122238452090004;observe(decision)
 elif fault=='stop':s.stop('original-stop',s.owner,s.session_epoch,decision)
 elif fault=='release':s.grip('right',False,s.owner,s.session_epoch,decision)
 elif fault=='tracking_false':s.set_tracking('right',False,decision)
 elif fault=='focus_false':s.set_health(decision,focused=False)
 elif fault=='clock_loss':s.set_health(decision,clock_valid=False)
 elif fault=='scene':s.revise(decision,scene_revision=s.scene_revision+1)
 accepted=False
 with d.ingress_batch(lambda:decision+1):
  if fault=='malformed':
   with pytest.raises(ValueError):decode_intent(b'{}')
  elif fault!='no_pose':
   proof=f['available_proof_at_native_receipt'];x=right['original'];w=decode_intent(bytes.fromhex(x['raw_hex']));i=to_domain_intent(w,ClockProof(**proof),decision,expected_robot_id=s.robot_id,authenticated_participant=s.owner)
   if fault=='expired_source':i=replace(i,source=replace(i.source,earliest_ns=decision-200_000_000,latest_ns=decision-200_000_000))
   if fault=='expired_proof':i=replace(i,source=replace(i.source,proof_expires_ns=decision-1))
   accepted=d.submit_bound_intent(i,w.state_binding,decision)
   if fault=='replay':assert not d.submit_bound_intent(i,w.state_binding,decision)
 assert accepted is (fault in(None,'replay'))
 if fault in(None,'replay'):
  assert s.channels['right'].generation==3 and s.channels['right'].latest.sequence==623
  assert s.channels['right'].latest.source.original==17623500000
  for row in f['physics_after_seed']:
   if decision<row['original_ns']<=2122238435242360:observe(row['original_ns']);d.tick(row['original_ns']);s.tick(row['original_ns'])
  assert all(c.grabbed for c in s.channels.values())
 else:
  later=max(decision+1,2122238435242360);observe(later);d.tick(later);s.tick(later)
  assert not s.channels['right'].grabbed
 assert not d._ingress_batch_active

def transport():
 t=LoopbackTransport.__new__(LoopbackTransport);t.control_poll_limit=32;t.control_handoff_capacity=64;t._direct_client_acks=True
 t.channels={n:Queue()for n in('status','received_stop','received_actions','received_acks','received_left','received_right','capture','decoded')}
 return t

def test_real_transport_reads_original_stop_fifo_and_one_per_arm_without_capture_decode():
 t=transport()
 for n in t.channels:
  for j in range(2 if n in('received_left','received_right')else 64):t.channels[n].put({'kind':n,'serial':j,'received_ns':2122238415376008,'data':b'original'})
 rows=t.poll(inputs_only=True)
 assert [r['kind']for r in rows[:8]]==['received_stop']*8
 assert len(rows)==42 and [r['kind']for r in rows[-2:]]==['received_left','received_right']
 assert all(r['received_ns']==2122238415376008 and r['data']==b'original'for r in rows)
 assert all(t.channels[n].qsize()==64 for n in('status','capture','decoded','received_acks'))
 assert all(t.channels[n].qsize()==1 for n in('received_left','received_right'))
 assert t.channels['received_actions'].qsize()==32

@pytest.mark.parametrize('kwargs',[{'inputs_only':1},{'inputs_only':None},{'controls_only':True,'inputs_only':True}])
def test_transport_rejects_ambiguous_modes(kwargs):
 with pytest.raises(ValueError):transport().poll(**kwargs)

@pytest.mark.parametrize('selected,enabled',[(False,True),(True,False),(True,True)])
def test_health_owner_selected_path_does_no_rebuild_and_pumps_before_return(selected,enabled):
 x=SessionData.__new__(SessionData);x.owner_thread=threading.get_ident();x.closed=False;x.phase='active';seen=[]
 x.watch=SimpleNamespace(death=lambda:None);x.runtime=SimpleNamespace(supervisor=SimpleNamespace(operator_enabled=enabled))
 x.actions=SimpleNamespace(dispatcher=SimpleNamespace(handoff_witness_policy=POLICY if selected else None),pump=lambda p:seen.append(('pump',p)))
 x.route=SimpleNamespace(poll=lambda now,**kw:(seen.append(('poll',now,kw))or([{'original':623}],[])))
 x._document_notice=lambda now:None;x._poll=lambda *a,**kw:pytest.fail('advanced recovery');x._block=lambda why:pytest.fail(why)
 x.poll_health(2122238415992472)
 assert seen==([('poll',2122238415992472,{'inputs_only':True}),('pump',[{'original':623}])]if selected and enabled else[])

@pytest.mark.parametrize('loss',['death','document'])
def test_health_loss_is_immediate_before_any_pose(loss):
 x=SessionData.__new__(SessionData);x.owner_thread=threading.get_ident();x.closed=False;x.phase='active';seen=[];token=object()
 x.watch=SimpleNamespace(death=lambda:token if loss=='death'else None);x.runtime=SimpleNamespace(supervisor=SimpleNamespace(operator_enabled=True));x.actions=SimpleNamespace(dispatcher=SimpleNamespace(handoff_witness_policy=POLICY),pump=lambda _:pytest.fail('loss pumped pose'))
 x.route=SimpleNamespace(poll=lambda *a,**kw:pytest.fail('loss read pose'));x._document_notice=lambda _:token if loss=='document'else None;x._begin=lambda row:seen.append(row)
 x.poll_health(1);assert seen==[token]

def test_native_input_mode_skips_capture_offer_decode_status_and_preserves_typed_intent(monkeypatch):
 import native_route
 f=json.loads(FIX.read_text());row=f['events'][1];raw=bytes.fromhex(row['original']['raw_hex']);w=decode_intent(raw);event={'kind':'intent','data':raw,'parsed_intent':ParsedIntent(raw),'participant_id':w.participant_id,'received_ns':2122238415376008}
 r=NativeRoute.__new__(NativeRoute);seen=[];r.sync_revision=lambda:seen.append('revision');r.transport=SimpleNamespace(poll=lambda **kw:(seen.append(kw)or[event]));r.render=SimpleNamespace(status=lambda:pytest.fail('renderer status on small path'));r.record=lambda row:seen.append(row);r.counts={'received_intents':0};r.next_capture_ns=0
 packets,decoded=r._poll(2122238415992472,inputs_only=True)
 assert packets==[event] and decoded==[] and r.counts['received_intents']==1
 assert seen[1]=={'inputs_only':True} and seen[2]['received_ns']==2122238415376008


@pytest.mark.parametrize('fault',[None,'default','stop','release','clock_loss','prior_physics_expiry'])
def test_full_selected_health_native_browser_dispatcher_path_is_single_and_original(monkeypatch,fault):
 import browser_actions
 from teleop_v2.actions import WireAction,encode_action,parse_action
 f,s,d,observe=seed(monkeypatch);assert submit(s,d,f['events'][0],f['events'][0]['original']['received_ns'])
 at=2122238415992472
 if fault=='prior_physics_expiry':d.tick(2122238434299574);at=2122238452090004
 observe(at)
 if fault=='default':d.handoff_witness_policy=None
 t=transport();t.take_browser_clock_receipt=lambda:(_ for _ in()).throw(Empty());acks=[];t.offer_dispatch_ack=lambda ack:(acks.append(ack)or True)
 row=f['events'][1];raw=bytes.fromhex(row['original']['raw_hex']);w=decode_intent(raw)
 packet=dict(kind='intent',data=raw,parsed_intent=ParsedIntent(raw),participant_id=s.owner,received_ns=2122238415376008)
 t.channels['received_right'].put(packet)
 if fault in('stop','release'):
  kind='stop'if fault=='stop'else'grip';side='global'if fault=='stop'else'right';stamp=replace(s.stamp('right'),grab_generation=0)if side=='global'else s.stamp('right')
  kw={}if kind=='stop'else dict(pressed=False,edge_generation=d._leases['grip:right'].edge_generation+1,edge_source_ns=17623500000)
  a=WireAction(kind,'between-quanta-'+fault,s.robot_id,s.owner,side,stamp,999999,17623500000,s.source_clock_epoch,**kw);b=encode_action(a)
  t.channels['received_stop'if kind=='stop'else'received_actions'].put(dict(kind='action',data=b,parsed_action=parse_action(b),participant_id=s.owner,received_ns=2122238415376008))
 runtime=SimpleNamespace(supervisor=s,configuration=SimpleNamespace(arm_control_policy='ik_position_v1'))
 r=NativeRoute.__new__(NativeRoute);r.closed=False;r.retired=False;r.health_fault=None;r._child_fault=lambda:None;r.sync_revision=lambda:None;r.runtime=runtime;r.transport=t;r.render=SimpleNamespace(status=lambda:pytest.fail('small path entered renderer'));r.control_events=[];r.control_handoff_capacity=64;r.rows=[];r.record=r.rows.append;r.next_capture_ns=0;r.counts=dict(received_intents=0,received_actions=0,received_acks=0,control_event_drops=0)
 owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions);owner.closed=False;owner._body_owner=True;owner._clock_failed=False;owner.proof=None if fault=='clock_loss'else ClockProof(**f['available_proof_at_native_receipt']);owner.rows=[];owner.dispatcher=d;owner.runtime=runtime;owner.route=r;owner.counts=dict(actions=0,acks=0,ack_offer_losses=0,intents=0,intents_admitted=0,unqualified_clock=0,invalid_history=0)
 x=SessionData.__new__(SessionData);x.owner_thread=threading.get_ident();x.closed=False;x.phase='active';x.watch=SimpleNamespace(death=lambda:None);x.runtime=runtime;x.route=r;x.actions=owner;x._document_notice=lambda _:None;x._block=lambda why:pytest.fail(why)
 clock=[at]
 def now():clock[0]+=100;return clock[0]
 monkeypatch.setattr(browser_actions.time,'monotonic_ns',now)
 tick=d.tick;ticks=[]
 def counted(at):ticks.append(at);tick(at)
 monkeypatch.setattr(d,'tick',counted)
 x.poll_health(at);x.poll_health(now())
 assert t.channels['received_right'].qsize()==(1 if fault=='default'else 0)
 assert owner.counts['intents']==(0 if fault=='default'else 1)
 assert owner.counts['intents_admitted']==(1 if fault is None else 0)
 assert len(ticks)==(0 if fault=='default'else 1)
 if fault is None:
  assert s.channels['right'].generation==3 and s.channels['right'].latest.sequence==623
  assert owner.rows[0]['raw_hex']==row['original']['raw_hex']
  assert r.rows[0]['received_ns']==2122238415376008
 elif fault in('stop','release'):
  assert acks[0].accepted and owner.rows[0]['kind']=='action'
  assert not s.channels['right'].grabbed
 if fault=='stop':assert s.stop_latched
 assert not r.control_events and not d._ingress_batch_active
