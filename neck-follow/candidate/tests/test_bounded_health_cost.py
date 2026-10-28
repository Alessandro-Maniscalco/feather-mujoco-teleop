"""Empty health work is omitted; clock and original physics fences remain."""
from pathlib import Path
from queue import Queue,Empty
from types import SimpleNamespace
import threading
import pytest
from teleop_v2.operator_link import ClockExchange
from teleop_v2.transport import ClockProof
from browser_actions import BrowserActions
from session_data import SessionData
from test_between_quanta_input import seed
NOW=2122238415992472

def owner(monkeypatch):
 import browser_actions
 f,s,d,observe=seed(monkeypatch);observe(NOW);monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:NOW)
 receipts=Queue();route=SimpleNamespace(control_events=[],take_control_events=lambda:[],sync_revision=lambda:None)
 route.transport=SimpleNamespace(take_browser_clock_receipt=receipts.get_nowait,offer_dispatch_ack=lambda _:True)
 a=BrowserActions.__new__(BrowserActions);a.closed=False;a._body_owner=True;a._clock_failed=False;a.proof=ClockProof(**f['available_proof_at_native_receipt']);a.rows=[];a.dispatcher=d;a.runtime=SimpleNamespace(supervisor=s,configuration=SimpleNamespace(arm_control_policy='ik_position_v1'));a.route=route;a.counts=dict(actions=0,acks=0,ack_offer_losses=0,intents=0,intents_admitted=0,unqualified_clock=0,invalid_history=0,clock_proofs=0,clock_conflicts=0)
 x=SessionData.__new__(SessionData);x.owner_thread=threading.get_ident();x.closed=False;x.phase='active';x.watch=SimpleNamespace(death=lambda:None);x.runtime=a.runtime;x.actions=a;x.route=route;x._document_notice=lambda _:None;x._block=lambda why:pytest.fail(why)
 route.poll=lambda now,**kw:([],[])
 return f,s,d,observe,a,x,receipts

def test_twenty_empty_callbacks_write_no_handoff_but_owner_expires_original_source(monkeypatch):
 import browser_actions
 f,s,d,observe,a,x,q=owner(monkeypatch);ticks=[];tick=d.tick
 def counted(now):ticks.append(now);tick(now)
 monkeypatch.setattr(d,'tick',counted)
 for step in range(20):
  now=NOW+(step+1)*2_000_000;monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:now);observe(now)
  x.poll_health(now)
  assert len(ticks)==step
  # Exact existing BodyRuntime._enforce ordering: expiry before physics.
  d.tick(now);s.tick(now)
  assert s.channels['right'].grabbed is (now<2122238432718999)
 assert len(ticks)==20 and not a.rows and not d._ingress_batch_active
 assert a.counts['actions']==a.counts['intents']==0

@pytest.mark.parametrize('fault',['missing','expired','conflict'])
def test_empty_input_does_not_hide_clock_loss(monkeypatch,fault):
 import browser_actions
 f,s,d,observe,a,x,q=owner(monkeypatch)
 if fault=='missing':a.proof=None
 elif fault=='expired':
  now=a.proof.expires_ns+1;observe(now);monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:now)
 else:
  be=17600000000;off=a.proof.offset_lower_ns+30_000_000
  q.put(ClockExchange('bounded-clock-conflict',s.source_clock_epoch,be+off,be,be+1000,be+1000+off+1000))
 x.poll_health(NOW)
 assert not s.clock_valid and not any(c.grabbed for c in s.channels.values())
 assert not any(row['kind']=='ingress_batch'for row in a.rows)
 if fault=='conflict':assert a._clock_failed and a.counts['clock_conflicts']==1 and q.empty()


def test_new_clock_proof_is_consumed_on_empty_callback_without_renewing_input(monkeypatch):
 f,s,d,observe,a,x,q=owner(monkeypatch);old={k:v.source for k,v in d._leases.items()};be=17600000000
 q.put(ClockExchange('bounded-clock-refresh',s.source_clock_epoch,be+a.proof.offset_lower_ns,be,be+1000,be+1000+a.proof.offset_upper_ns))
 x.poll_health(NOW)
 assert q.empty()and a.counts['clock_proofs']==1 and s.clock_valid
 assert [r['kind']for r in a.rows]==['clock_proof']
 assert {k:v.source for k,v in d._leases.items()}==old
 assert not d._ingress_batch_active


@pytest.mark.parametrize('loss',['death','document','native_fault'])
def test_empty_optimization_keeps_dependency_losses_before_any_handoff(monkeypatch,loss):
 f,s,d,observe,a,x,q=owner(monkeypatch);seen=[];token=object()
 if loss=='death':x.watch=SimpleNamespace(death=lambda:token)
 if loss=='document':x._document_notice=lambda _:token
 x._begin=lambda row:seen.append(row)
 if loss=='native_fault':
  def poll(now,**kwargs):s.set_health(now,healthy=False);return [],[]
  x.route.poll=poll
 x.poll_health(NOW)
 if loss=='native_fault':assert not s.healthy and not any(c.grabbed for c in s.channels.values())
 else:assert seen==[token]
 assert not a.rows


def test_closed_clock_callback_is_inert(monkeypatch):
 f,s,d,observe,a,x,q=owner(monkeypatch);a.closed=True;proof=a.proof
 assert a.poll_clock()is False and a.proof is proof and not a.rows


@pytest.mark.parametrize('kind',['stop','grip','focus'])
def test_control_only_handoff_still_fences_and_acknowledges_before_physics(monkeypatch,kind):
 from dataclasses import replace
 from teleop_v2.actions import WireAction,encode_action,parse_action
 f,s,d,observe,a,x,q=owner(monkeypatch);side='right'if kind=='grip'else'global';stamp=s.stamp('right')if side=='right'else replace(s.stamp('right'),grab_generation=0)
 kw={}if kind=='stop'else dict(pressed=False,edge_generation=d._leases[kind+':'+side].edge_generation+1,edge_source_ns=17623500000)
 action=WireAction(kind,'health-control-'+kind,s.robot_id,s.owner,side,stamp,999999,17623500000,s.source_clock_epoch,**kw);raw=encode_action(action)
 x.route.control_events=[dict(kind='action',data=raw,parsed_action=parse_action(raw),participant_id=s.owner,received_ns=2122238415376008)]
 def take():rows=x.route.control_events;x.route.control_events=[];return rows
 x.route.take_control_events=take;acks=[];x.route.transport.offer_dispatch_ack=lambda ack:(acks.append(ack)or True)
 x.poll_health(NOW)
 assert not x.route.control_events and len(acks)==1 and acks[0].accepted
 assert [row['kind']for row in a.rows]==['action','ingress_batch']
 assert a.counts['actions']==1 and a.counts['intents']==0 and not s.channels['right'].grabbed
 if kind=='stop':assert s.stop_latched
 if kind=='focus':assert not s.focused
