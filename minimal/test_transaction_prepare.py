"""Private prep-before-authority feasibility and freshness counterexamples."""
import time
import pytest
from collections import defaultdict
from types import SimpleNamespace as NS
from runtime import MinimalRuntime,configuration
import runtime
from transaction_test_support import CANDIDATE,rig,initial,prepare_recovery,HAZARD,observe,check_reader
from browser_actions import BrowserActions
from teleop_v2.operator_link import feedback
import native_driver.sdk as sdk

def browser_feedback(rt,f):
 packets=[];b=BrowserActions.__new__(BrowserActions);b.closed=False;b.runtime=rt;b.dispatcher=f.dispatch
 b._body_owner=True;b._reset_blockers=False;b.counts=defaultdict(int);b.rows=[]
 b.route=NS(transport=NS(offer_operator_feedback=lambda raw:packets.append(raw) or True))
 b.feedback();return feedback(packets[0])

def null_create(monkeypatch):
 lib=sdk.prepare();monkeypatch.setattr(lib,'driver_create',lambda *args:0)

def test_initial_rearm_refusal_does_not_enable_support_or_authority(monkeypatch):
 with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
  f=initial(rt);native=rt.native;monkeypatch.setattr(native.driver,'rearm_at_rest',lambda *_:False);ack=f.state('y',True)
  assert not ack.accepted and ack.reason=='enable_rejected'
  assert not rt.plant.support_enabled and rt.native is native and native.driver.ctx and not rt.supervisor.operator_enabled
  event=next(e for e in rt.events if e.get('kind')=='native_setup_failed')
  assert event['where']=='enable' and event['retained_native_context_present']
  status=browser_feedback(rt,f);assert not status['lifecycle']['support_enabled'] and not status['lifecycle']['operator_enabled']
  assert status['lifecycle']['phase']=='disabled' and status['lifecycle']['reason']=='native_setup_failed'
  print('prepared_initial_failure',event,'feedback',status['label'],status['lifecycle'])

def test_held_y_rearm_refusal_preserves_native_and_no_grab(monkeypatch,rig):
 rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch);ctx=old.driver.ctx
 monkeypatch.setattr(old.driver,'rearm_at_rest',lambda *_:False);ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
 assert not ack.accepted and ack.reason=='grab_rejected'
 assert rt.native is old and old.driver.ctx==ctx and rt.plant.support_enabled
 assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated and not any(c.grabbed for c in rt.supervisor.channels.values())
 event=next(e for e in rt.events if e.get('kind')=='native_setup_failed')
 assert event['where']=='held_y_rearm' and event['retained_native_context_present']
 status=browser_feedback(rt,f);assert status['lifecycle']['support_enabled'] and not status['lifecycle']['operator_enabled']
 assert status['lifecycle']['phase']=='supported_hold' and status['lifecycle']['reason']=='native_setup_failed'
 from transaction_test_support import observe
 observe(rt)
 from transaction_test_support import check_reader
 check_reader(rt,f)
 print('prepared_held_y_failure',event,'feedback',status['label'],status['lifecycle'])

def test_slow_initial_rearm_must_not_accept_expired_original(monkeypatch):
 with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
  f=initial(rt);ctor=rt.native.rearm_at_rest
  def slow(*args,**kwargs):
   time.sleep(.25);return ctor(*args,**kwargs)
  monkeypatch.setattr(rt.native,'rearm_at_rest',slow);ack=f.state('y',True)
  source=f.dispatch.y_gesture.last['source'];observed=time.monotonic_ns()
  print('slow_initial',ack.accepted,ack.reason,'original_age_ns',source.upper_age(observed),'operator_enabled',rt.supervisor.operator_enabled)
  assert source.upper_age(observed)>=200_000_000
  assert not ack.accepted and not rt.supervisor.operator_enabled

def test_slow_held_y_rearm_must_not_accept_expired_original(monkeypatch,rig):
 rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch);ctor=old.rearm_at_rest
 def slow(*args,**kwargs):
  time.sleep(.25);return ctor(*args,**kwargs)
 monkeypatch.setattr(rt.native,'rearm_at_rest',slow)
 ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
 source=f.dispatch._leases['y:global'].source;observed=time.monotonic_ns()
 print('slow_held_y',ack.accepted,ack.reason,'y_original_age_ns',source.upper_age(observed),'grabbed',rt.supervisor.channels['left'].grabbed)
 assert source.upper_age(observed)>=200_000_000
 assert not ack.accepted and not rt.supervisor.operator_enabled and not rt.supervisor.channels['left'].grabbed

def test_slow_rearm_must_not_ack_expired_reenable(monkeypatch):
 from teleop_v2.y_gesture import EnableDisableRequest
 with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
  f=initial(rt);assert f.state('y',True).accepted;f.health();assert f.state('y',False).accepted
  now=time.monotonic_ns();req=EnableDisableRequest(kind='disable',edge_generation=0,edge_original_ns=now,source_original_ns=now,recognized_ns=now,context=rt.operations.context())
  assert rt.request_operation(req,now);assert rt.operations.abort('test_abort',time.monotonic_ns())
  for _ in range(6):
   tick=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-tick)))
  f.health();assert f.state('y',False).accepted
  old=rt.native;real_rearm=old.rearm_at_rest
  def slow_rearm():time.sleep(.25);return real_rearm()
  monkeypatch.setattr(old,'rearm_at_rest',slow_rearm);ack=f.state('y',True)
  observed=time.monotonic_ns();source=f.dispatch.y_gesture.last['source']
  print('slow_old_close',ack.accepted,ack.reason,'original_age_ns',source.upper_age(observed),'ack_age_ns',observed-ack.ack_time_ns,'enabled',rt.supervisor.operator_enabled)
  assert source.upper_age(observed)>=200_000_000
  assert not ack.accepted and not rt.supervisor.operator_enabled

