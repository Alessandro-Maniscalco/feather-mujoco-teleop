"""Private tests: retain Stop across rejoin without restoring authority."""
import pytest
import rejoin_recovery
from test_rejoin_health_cause import make,start,ready_inputs,CLOCK
from teleop_v2.domain import MotionMode

def prep(monkeypatch,*,already_stopped=True):
 r,f,t=make();s=r.supervisor
 if already_stopped:assert s.stop('old-stop',s.owner,s.session_epoch,t)
 g,now=start(r,f,t)
 monkeypatch.setattr(rejoin_recovery,'_release_clock',lambda:CLOCK[0]+10)
 s.set_health(now+1,clock_valid=True)
 return r,s,g,now

def measured_rest(r,now):
 for c in r.supervisor.channels.values():c.mode=MotionMode.HOLDING;c.stationary=True
 r.last_observation.sample_ns=now

def test_valid_new_stop_before_readiness_retains_stop_and_disarmed_state(monkeypatch):
 r,s,g,now=prep(monkeypatch);assert s.stop('new-stop',s.owner,s.session_epoch,now+2)
 assert s.stop_latched and s.stop_generation==2 and not s.operator_enabled
 measured_rest(r,now+2);route,view=ready_inputs(r)
 assert g.admit_ready(route,view,now+3) and g.phase=='ready'
 assert s.healthy and s.stop_latched and s.stop_generation==2 and not s.operator_enabled and not s.calibrated

@pytest.mark.parametrize('case',['unlatched_latch_without_generation','unlatched_generation_without_latch','cleared_latch','backwards_generation','independent_health','identity','wrong_session','deadline'])
def test_unrelated_or_unsafe_changes_still_fail_closed(monkeypatch,case):
 r,s,g,now=prep(monkeypatch,already_stopped=not case.startswith('unlatched_'))
 if case=='unlatched_latch_without_generation':s.stop_latched=True
 elif case=='unlatched_generation_without_latch':s.stop_generation+=1
 elif case=='cleared_latch':s.stop_latched=False
 elif case=='backwards_generation':s.stop_generation=0
 elif case=='independent_health':
  assert s.stop('new-stop',s.owner,s.session_epoch,now+2);s.set_health(now+3,healthy=False)
 elif case=='identity':
  assert s.stop('new-stop',s.owner,s.session_epoch,now+2);r.configuration.identity='other'
 elif case=='wrong_session':
  assert s.stop('new-stop',s.owner,s.session_epoch,now+2);s.session_epoch='other'
 elif case=='deadline':
  assert s.stop('new-stop',s.owner,s.session_epoch,now+2);g.deadline_ns=now+4
 measured_rest(r,now+3);route,view=ready_inputs(r)
 assert not g.admit_ready(route,view,now+4) and g.phase=='blocked'
 assert not s.healthy and not s.operator_enabled

def test_stop_generation_cannot_be_advanced_in_waiting_rest(monkeypatch):
 r,f,t=make();s=r.supervisor;assert s.stop('old',s.owner,s.session_epoch,t)
 g=rejoin_recovery.MinimalRejoinRecovery(r,f);assert g.phase=='waiting_rest'
 s.stop_generation+=1
 assert not g._context(t+1) and g.phase=='blocked'

def test_original_authenticated_wire_stop_during_rejoin_is_accepted_and_not_rearmed(monkeypatch):
 from dataclasses import replace
 from teleop_v2.actions import ActionDispatcher,WireAction,encode_action
 from teleop_v2.transport import ClockProof
 r,s,g,now=prep(monkeypatch);stamp=replace(s.stamp('left'),grab_generation=0)
 action=WireAction('stop','new-wire-stop','sim','operator','global',stamp,1,now+2,s.source_clock_epoch)
 proof=ClockProof(s.source_clock_epoch,0,0,now,now+10_000_000_000,0)
 ack=ActionDispatcher(s,select=lambda *_:None).dispatch(encode_action(action),now+2,authenticated_participant='operator',proof=proof)
 assert ack is not None and ack.accepted and ack.reason=='stopped' and s.stop_generation==2
 measured_rest(r,now+2);route,view=ready_inputs(r)
 assert g.admit_ready(route,view,now+3) and s.stop_latched and not s.operator_enabled and not s.calibrated

@pytest.mark.parametrize('kind',['stop','b'])
def test_first_authenticated_stop_from_unlatched_start_remains_latched_and_disarmed(monkeypatch,kind):
 from dataclasses import replace
 from teleop_v2.actions import ActionDispatcher,WireAction,encode_action
 from teleop_v2.transport import ClockProof
 r,s,g,now=prep(monkeypatch,already_stopped=False);stamp=replace(s.stamp('left'),grab_generation=0)
 extra={} if kind=='stop' else {'pressed':True,'edge_generation':0,'edge_source_ns':now+2}
 action=WireAction(kind,'first-stop','sim','operator','global',stamp,1,now+2,s.source_clock_epoch,**extra)
 proof=ClockProof(s.source_clock_epoch,0,0,now,now+10_000_000_000,0)
 ack=ActionDispatcher(s,select=lambda *_:None).dispatch(encode_action(action),now+2,authenticated_participant='operator',proof=proof)
 assert ack and ack.accepted and ack.reason=='stopped' and s.stop_generation==1 and s.stop_latched
 measured_rest(r,now+2);route,view=ready_inputs(r)
 assert g.admit_ready(route,view,now+3) and s.stop_latched and not s.operator_enabled and not s.calibrated

def test_real_reset_gesture_and_matching_ack_cannot_clear_stop_while_health_fenced(monkeypatch):
 from teleop_v2.domain import ResetRequest
 r,s,g,now=prep(monkeypatch,already_stopped=False)
 assert s.stop('first-stop',s.owner,s.session_epoch,now+2)
 assert s.button_b(False,s.owner,s.session_epoch,now+3) is None
 assert s.button_b(True,s.owner,s.session_epoch,now+4) is None
 later=now+2_100_000_004
 assert s.button_b(False,s.owner,s.session_epoch,later) is None
 assert s.pending_reset is None and s.stop_latched and not s.healthy
 request=ResetRequest(1,s.session_epoch,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision,later)
 s.pending_reset=request
 assert not s.acknowledge_reset(request,later+1) and s.stop_latched and not s.healthy
 s.pending_reset=None
 assert not s.operator_enabled and not s.calibrated
