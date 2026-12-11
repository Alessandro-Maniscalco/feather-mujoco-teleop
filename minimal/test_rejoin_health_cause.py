"""Private synthetic cause-identity tests; no MuJoCo owner or service."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys, time
import pytest

C = Path(__file__).resolve().parents[1] / 'neck-follow/candidate'
sys.path[:0] = [str(C/'src'), str(C/'tools'), str(Path(__file__).parent)]
from browser_actions import BrowserActions
from browser_document import BrowserRejoin
import rejoin_recovery
from rejoin_recovery import MinimalRejoinRecovery
from runtime import MinimalRuntime
from session_recovery import DataFailure
from teleop_v2.domain import Supervisor, MotionMode
from teleop_v2.actions import ActionDispatcher
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.operator_link import unpack

CLOCK=[0]

@pytest.fixture(autouse=True)
def controlled_release_clock(monkeypatch):
    monkeypatch.setattr(rejoin_recovery, '_release_clock', lambda:CLOCK[0])

class Runtime:
    status_label = MinimalRuntime.status_label
    def external_fault(self, reason, now, details=None):
        self.faults.append(dict(reason=reason))
        self.supervisor.set_health(now, healthy=False)
    def at_rest(self, now): return True

class Rows(list):
    def append(self, item): super().append(item); return True

def make():
    t = time.monotonic_ns()
    CLOCK[0] = t + 240_000_100
    s = Supervisor(robot_id='sim', config_hash='config', model_hash='model',
        source_clock_epoch='old-clock', plant_clock_epoch='plant',
        resolve_capture=lambda _:None, require_enable=True)
    assert s.connect('operator', 'old-session', t, authenticated=True)
    r = Runtime(); r.supervisor=s; r.faults=[]; r.closed=False; r.collision_hold=None
    r.configuration=NS(identity='config', controls=BodyInputPolicy(.25,.4,.02,binding='direct-stick-robot-relative-v1')); r.model=NS(identity='model')
    r.profile=NS(raw={'policy':'fixture'}); r.body=NS(brake=lambda:None)
    r.wheels=NS(brake=lambda:None); r.pending={}; r.events=[]; r.sources={'left':None}
    r.arm_intents={'left':None}; r.wheel_source=None; r.checked_targets={}
    r.body_frame=None; r._park_health_origin=None; r.actions=object()
    r.operations=NS(parking=False, phase='disabled', reason='browser_rejoin', generation=0)
    r.plant=NS(support_enabled=False); r.observation_sequence=1
    r.rest_start=(t, 0.); r.last_observation=NS(sample_ns=t, revision=1, simulation_time_s=0.)
    failure=BrowserRejoin('old-session',1,t,'a'*32,'b'*32,t-600_000_000,t-100_000_000)
    return r, failure, t

def start(r, failure, t):
    g=MinimalRejoinRecovery(r, failure); s=r.supervisor
    assert not s.connected and not s.healthy and not s.operator_enabled
    for n in range(7):
        now=t+n*40_000_000
        r.last_observation=NS(sample_ns=now, revision=n+2, simulation_time_s=n*.04)
        rested=g.advance_rest(now)
    assert rested
    context=g.begin_fresh_session(now)
    assert context and s.connected and not s.healthy and not s.operator_enabled
    assert context['session'] != failure.session and context['browser_clock_epoch'] != 'old-clock'
    for c in s.channels.values(): c.mode=MotionMode.HOLDING; c.stationary=True
    return g, now

def ready_inputs(r):
    return (NS(runtime=r, health_fault=None, ready=True, counts={'decoded':2}),
            NS(ready=NS(is_set=lambda:True), process=NS(exitcode=None), encoder=NS(process=NS(exitcode=None))))

def feedback(r, *, reset_blockers=False):
    packets=[]; a=BrowserActions.__new__(BrowserActions);a.closed=False;a.runtime=r;a._body_owner=True
    a._reset_blockers=reset_blockers
    if reset_blockers:a.dispatcher=ActionDispatcher(r.supervisor,select=lambda *_:None)
    a.route=NS(transport=NS(offer_operator_feedback=lambda raw:packets.append(raw)))
    a.rows=Rows();a.counts={};a.feedback()
    return unpack(packets[0])

def test_rejoin_fence_stays_unhealthy_but_feedback_is_holding_until_ready():
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    assert s.status_label=='Holding' and r.status_label=='Holding'
    packet=feedback(r)
    assert packet['label']=='Holding' and packet['lifecycle']['operator_enabled'] is False
    assert not s.healthy and not s.operator_enabled and not s.calibrated
    assert not s.enable_ready(now+1)
    s.set_health(now+2, clock_valid=True)
    route,view=ready_inputs(r)
    assert g.admit_ready(route,view,now+3)
    assert s.healthy and not s.operator_enabled and not s.calibrated
    assert s._rejoin_health_fence is None and g.phase=='ready'


def test_disarmed_standby_waits_and_replaces_an_incomplete_browser():
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    route,view=ready_inputs(r)
    g.deadline_ns=now+1_000_000_000
    g.wait_for_operator(now,route,view)
    assert g.deadline_ns==now+30_000_000_000
    assert not g.admit_ready(route,view,now) and not s.healthy

    first_session,first_clock=s.session_epoch,s.source_clock_epoch
    next_browser=BrowserRejoin(first_session,1,now+1,'b'*32,'c'*32,now-600_000_000,now-100_000_000)
    assert g.replace_disarmed_operator(next_browser)
    assert not s.connected and not s.healthy and not s.operator_enabled
    assert s.rejoin_health_fence_matches(g)
    for n in range(7):
        sample=now+2+n*40_000_000
        r.last_observation=NS(sample_ns=sample,revision=n+10,simulation_time_s=.24+n*.04)
        rested=g.advance_rest(sample)
    assert rested and g.begin_fresh_session(sample)
    assert s.session_epoch!=first_session and s.source_clock_epoch!=first_clock
    assert s.connected and not s.operator_enabled and not s.clock_valid and not s.healthy

@pytest.mark.parametrize('restore',[False,True])
@pytest.mark.parametrize('via_setter',[False,True])
def test_independent_health_loss_during_fence_cannot_be_hidden_or_cleared(restore,via_setter):
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    if via_setter:s.healthy=False
    else:s.set_health(now+1,healthy=False)
    if restore:s.set_health(now+2,healthy=True)
    assert not s.healthy and s.status_label=='Fault' and feedback(r)['label']=='Fault'
    s.set_health(now+3,clock_valid=True)
    route,view=ready_inputs(r)
    assert not g.admit_ready(route,view,now+4) and g.phase=='blocked'
    assert not s.healthy and not s.operator_enabled
    with pytest.raises(ValueError,match='rejoin_health_fence_invalid'):
        s.end_rejoin_health_fence(g,now+5)

@pytest.mark.parametrize('kind',['fault','identity','profile','wrong_session','wrong_clock','stop_generation','expired','blocked','enabled','grab','pending'])
def test_nonmatching_or_faulted_rejoin_is_not_relabelled(kind):
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    if kind=='fault':r.external_fault('plant',now+1)
    elif kind=='identity':r.configuration.identity='changed'
    elif kind=='profile':r.profile.raw['policy']='changed'
    elif kind=='wrong_session':s.session_epoch='other'
    elif kind=='wrong_clock':s.source_clock_epoch='other'
    elif kind=='stop_generation':s.stop_generation+=1
    elif kind=='expired':g.deadline_ns=time.monotonic_ns()
    elif kind=='blocked':g.phase='blocked'
    elif kind=='enabled':s.operator_enabled=True
    elif kind=='grab':s.channels['left'].grabbed=True
    elif kind=='pending':r.pending['left']=object()
    assert r.status_label=='Fault'
    if kind not in ('expired','blocked'):
        route,view=ready_inputs(r)
        assert not g.admit_ready(route,view,now+2) or kind in ('grab','pending') and g.phase=='starting'
    assert not s.healthy

def test_fault_and_stop_braking_disconnect_precedence():
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    s.channels['left'].mode=MotionMode.BRAKING
    assert r.status_label=='Stopping'
    s.channels['left'].mode=MotionMode.HOLDING
    s.stop_latched=True
    assert r.status_label=='Stopped'
    r.external_fault('plant',now+1)
    assert r.status_label=='Fault'
    r.faults.clear();s.connected=False
    assert r.status_label=='Disconnected'

def test_prior_health_loss_and_data_failure_never_become_rejoin_only():
    r,f,t=make();r.supervisor.set_health(t+1,healthy=False)
    f=BrowserRejoin('old-session',1,t+2,'a'*32,'b'*32,t-600_000_000,t-100_000_000)
    g=MinimalRejoinRecovery(r,f);s=r.supervisor
    assert g.phase=='blocked' and not s.healthy
    assert not g.advance_rest(t+3) and g.begin_fresh_session(t+3) is None
    assert s.connect('operator','unrelated-session',t+3,authenticated=True)
    for c in s.channels.values(): c.mode=MotionMode.HOLDING; c.stationary=True
    assert not s.healthy and r.status_label=='Fault' and not s.operator_enabled
    r,f,t=make();g=MinimalRejoinRecovery(r,DataFailure('operator','old-session',1,t))
    assert g.phase=='blocked' and r.faults and not r.supervisor.healthy

def test_wrong_owner_cannot_end_fence():
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    for owner in (object(), g):
        with pytest.raises(ValueError,match='rejoin_health_fence_invalid'):
            s.end_rejoin_health_fence(owner,now+1)
    assert not s.healthy and not s.operator_enabled

def test_readiness_gates_still_block_release():
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    route,view=ready_inputs(r)
    assert not g.admit_ready(route,view,now+1) and not s.healthy
    s.set_health(now+2,clock_valid=True);route.counts['decoded']=1
    assert not g.admit_ready(route,view,now+3) and not s.healthy
    route.counts['decoded']=2;view.process.exitcode=1
    assert not g.admit_ready(route,view,now+4) and not s.healthy

@pytest.mark.parametrize('race',['health','health_restore','fault','identity','stop'])
def test_loss_in_readiness_window_prevents_fence_release(race):
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    s.set_health(now+1,clock_valid=True)
    route,view=ready_inputs(r)
    class Counts:
        def __getitem__(self,key):
            assert key=='decoded'
            if race in ('health','health_restore'):
                s.set_health(now+2,healthy=False)
                if race=='health_restore': s.set_health(now+2,healthy=True)
            elif race=='fault':r.external_fault('racing_fault',now+2)
            elif race=='identity':r.configuration.identity='changed'
            else:s.stop_generation+=1
            return 2
    route.counts=Counts()
    assert not g.admit_ready(route,view,now+2)
    assert g.phase=='blocked' and not s.healthy and not s.operator_enabled
    assert r.status_label=='Fault'

@pytest.mark.parametrize('direct',[False,True])
def test_unexpected_healthy_true_write_during_fence_blocks_rejoin(direct):
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    if direct:s.healthy=True
    else:s.set_health(now+1,healthy=True)
    assert not s.healthy and r.status_label=='Fault'
    route,view=ready_inputs(r)
    assert not g.admit_ready(route,view,now+2) and g.phase=='blocked'
    assert not s.healthy and not s.operator_enabled

@pytest.mark.parametrize('mode',['deadline','rest_stale','clock_regress','deadline_boundary','rest_boundary'])
def test_release_uses_fresh_clock_and_original_observation(mode):
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    s.set_health(now+1,clock_valid=True);route,view=ready_inputs(r)
    original=r.last_observation.sample_ns
    if mode in ('deadline','deadline_boundary'):
        g.deadline_ns=now+50_000_000
        CLOCK[0]=g.deadline_ns+(1 if mode=='deadline' else 0)
    elif mode=='rest_stale':CLOCK[0]=now+50_000_001
    elif mode=='rest_boundary':CLOCK[0]=now+50_000_000
    else:CLOCK[0]=now-1
    admitted=g.admit_ready(route,view,now+2)
    assert r.last_observation.sample_ns==original
    if mode=='rest_boundary':
        assert admitted and s.healthy and not s.operator_enabled
        assert r.events[-1]['now_ns']==CLOCK[0]
    else:
        assert not admitted and not s.healthy and s._rejoin_health_fence is not None
        assert not s.operator_enabled
        if mode in ('deadline','deadline_boundary','clock_regress'):assert g.phase=='blocked'

@pytest.mark.parametrize('stall',['readiness','identity','rest'])
def test_delay_in_readiness_context_or_rest_cannot_extend_deadline(stall):
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    s.set_health(now+1,clock_valid=True);route,view=ready_inputs(r)
    g.deadline_ns=now+50_000_000
    if stall=='readiness':
        def ready():CLOCK[0]=now+100_000_000;return True
        view.ready=NS(is_set=ready)
    elif stall=='identity':
        original=g._profile_hash;calls=[0]
        def delayed_hash():
            calls[0]+=1
            if calls[0]==5:CLOCK[0]=now+100_000_000
            return original()
        g._profile_hash=delayed_hash
    else:
        calls=[0]
        def delayed_rest(_now):
            calls[0]+=1
            if calls[0]==2:CLOCK[0]=now+100_000_000
            return True
        r.at_rest=delayed_rest
    assert not g.admit_ready(route,view,now+2)
    assert g.phase=='blocked' and not s.healthy and s._rejoin_health_fence is not None
    assert not s.operator_enabled and r.last_observation.sample_ns==now

@pytest.mark.parametrize('failure',['view_exit','encoder_exit','route_fault','route_unready','late_deadline','late_config','late_profile'])
def test_fresh_release_rechecks_view_and_route_after_initial_readiness(failure):
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    s.set_health(now+1,clock_valid=True);route,view=ready_inputs(r);calls=[0]
    if failure=='late_deadline':g.deadline_ns=now+50_000_000
    def readiness():
        calls[0]+=1
        if calls[0]==2:
            if failure=='view_exit':view.process.exitcode=1
            elif failure=='encoder_exit':view.encoder.process.exitcode=1
            elif failure=='route_fault':route.health_fault='died'
            elif failure=='route_unready':route.ready=False
            elif failure=='late_config':r.configuration.identity='changed'
            elif failure=='late_profile':r.profile.raw['policy']='changed'
            else:CLOCK[0]=now+100_000_000
        return True
    view.ready=NS(is_set=readiness)
    assert not g.admit_ready(route,view,now+2)
    assert calls[0]==2 and not s.healthy and s._rejoin_health_fence is not None
    assert not s.operator_enabled
    if failure in ('late_deadline','late_config','late_profile'):assert g.phase=='blocked'


def test_rejoin_health_is_reported_as_a_stop_reset_blocker():
    r,f,t=make();g,now=start(r,f,t);s=r.supervisor
    assert s.stop('cross-feature-stop','operator',s.session_epoch,now+1)
    packet=feedback(r,reset_blockers=True)
    assert packet['schema']=='operator-feedback-v3' and packet['label']=='Stopping'
    assert 'health' in packet['reset_blockers']
    assert s.stop_latched and not s.healthy and not s.operator_enabled
