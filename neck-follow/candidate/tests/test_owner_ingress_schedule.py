"""Scheduled ordinary work never schedules control revocations or final fences."""
from collections import deque
from types import SimpleNamespace
from queue import Queue
import threading,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import pytest
from teleop_v2.loopback import LoopbackTransport
from teleop_v2.simple_body_runtime import SimpleBodyRuntime
from test_simple_body_runtime import configuration,context,runtime
import session_data
from session_data import SessionData


def test_actions_only_reads_all_original_control_order_and_no_pose_or_media():
    t=LoopbackTransport.__new__(LoopbackTransport);t.control_poll_limit=32;t.control_handoff_capacity=64
    t.channels={name:Queue()for name in('status','received_stop','received_actions','received_acks','received_left','received_right','capture','decoded')}
    t.channels['received_stop'].put(dict(kind='stop',original_ns=19))
    for i,value in enumerate((True,False,True,False)):
        t.channels['received_actions'].put(dict(kind='focus',pressed=value,sequence=i,original_ns=20+i))
    for name in('received_left','received_right','capture','decoded','status'):t.channels[name].put(name)
    rows=t.poll(actions_only=True)
    assert rows==[dict(kind='stop',original_ns=19)]+[dict(kind='focus',pressed=v,sequence=i,original_ns=20+i)for i,v in enumerate((True,False,True,False))]
    assert all(t.channels[name].qsize()==1 for name in('received_left','received_right','capture','decoded','status'))
    with pytest.raises(ValueError):t.poll(actions_only=True,inputs_only=True)
    with pytest.raises(ValueError):t.poll(actions_only=True,controls_only=True)
    with pytest.raises(ValueError):t.poll(actions_only=1)


def test_target_gate_only_schedules_work_and_keeps_one_original_cycle_submission(configuration,context):
    with runtime(configuration,context)as rt:
        now=[rt.last_observation.sample_ns];rt._admission_clock=lambda:now[0];calls=[]
        for name in('_poll_regions','_poll_ik','_replace_auxiliary','_schedule_ik'):
            setattr(rt,name,lambda value,n=name:calls.append((n,value)))
        assert rt._poll_target_ingress(now[0],force=True)
        assert len(calls)==4
        for delta in(1,2_000_000,7_999_999):
            now[0]=calls[0][1]+delta
            assert not rt._poll_target_ingress(now[0])
        now[0]=calls[0][1]+8_000_000
        assert rt._poll_target_ingress(now[0])
        assert [n for n,_ in calls].count('_schedule_ik')==1
        assert len(calls)==7
        # A long scheduling gap makes one attempt; there is no catch-up loop.
        now[0]+=50_000_000
        assert rt._poll_target_ingress(now[0]) and len(calls)==10


def session(clock,monkeypatch):
    monkeypatch.setattr(session_data.time,'monotonic_ns',lambda:clock[0])
    s=SessionData.__new__(SessionData);s.owner_thread=threading.get_ident();s.closed=False;s.phase='active'
    s.runtime=SimpleNamespace(ordinary_ingress_period_ns=8_000_000,supervisor=SimpleNamespace(operator_enabled=True))
    seen=[];pending=[];delivered=[]
    s.watch=SimpleNamespace(death=lambda:None);s._document_notice=lambda now:None
    s._block=lambda reason:pytest.fail(reason)
    def poll(now,**kw):
        seen.append((now,kw));s.route.control_events.extend(pending);pending.clear()
        return ([dict(kind='ordinary_pose')]if kw.get('inputs_only')else[]),[]
    s.route=SimpleNamespace(poll=poll,control_events=[])
    def pump(packets):
        delivered.extend(s.route.control_events);s.route.control_events.clear()
    s.actions=SimpleNamespace(dispatcher=SimpleNamespace(handoff_witness_policy='overlapping_original_true_edges_v1'),pump=pump,poll_clock=lambda:None)
    return s,seen,pending,delivered


def test_every_interval_consumes_false_edges_and_stop_when_pose_gate_closed(monkeypatch):
    clock=[100_000_000];s,seen,pending,delivered=session(clock,monkeypatch)
    s._next_pose_poll_ns=clock[0]+8_000_000
    originals=[]
    for i in range(4):
        event=dict(kind='stop'if i==3 else'focus',value=False,original_ns=clock[0],sequence=i)
        originals.append(event);pending.append(event);s.poll_health(clock[0]);clock[0]+=2_000_000
    assert delivered==originals
    assert all(kw==dict(actions_only=True)for _,kw in seen)


@pytest.mark.parametrize('loss',('stop','focus_false','tracking_false','grip_release'))
def test_loss_arriving_during_stalled_ordinary_work_is_read_before_return(monkeypatch,loss):
    clock=[100_000_000];s,seen,pending,delivered=session(clock,monkeypatch)
    pump=s.actions.pump
    def stalled(packets):
        pump(packets)
        if packets:
            clock[0]+=40_000_000
            pending.append(dict(kind=loss,original_ns=clock[0]-10_000_000))
    s.actions.pump=stalled;s.poll_health(clock[0])
    assert delivered==[dict(kind=loss,original_ns=130_000_000)]
    assert [kw for _,kw in seen]==[dict(inputs_only=True),dict(actions_only=True)]
    assert seen[1][0]==140_000_000


def test_owned_death_and_document_loss_bypass_ordinary_gate(monkeypatch):
    clock=[100_000_000];s,seen,pending,delivered=session(clock,monkeypatch);s._next_pose_poll_ns=clock[0]+8_000_000
    death=dict(role='transport',pid=91);begun=[];s.watch.death=lambda:death;s._begin=lambda value:begun.append(value)
    s.poll_health(clock[0]);assert begun==[death]and not seen
    s.watch.death=lambda:None;notice=object();s._document_notice=lambda now:notice
    s.poll_health(clock[0]);assert begun==[death,notice]and not seen


def test_urgent_route_never_enters_media_status_or_pose_slots():
    from native_route import NativeRoute
    t=LoopbackTransport.__new__(LoopbackTransport);t.control_poll_limit=32;t.control_handoff_capacity=64
    t.channels={name:Queue()for name in('status','received_stop','received_actions','received_acks','received_left','received_right','capture','decoded')}
    for name in('received_left','received_right','capture','decoded','status'):t.channels[name].put(name)
    r=NativeRoute.__new__(NativeRoute);r.closed=False;r.health_fault=None;r._child_fault=lambda:None;r.sync_revision=lambda:None;r.transport=t
    r.render=SimpleNamespace(status=lambda:pytest.fail('urgent quantum entered media status'))
    assert r.poll(100,actions_only=True)==([],[])
    assert all(t.channels[name].qsize()==1 for name in('received_left','received_right','capture','decoded','status'))


@pytest.mark.parametrize('explicit',(False,True))
def test_region_dispatch_uses_fresh_post_materialization_clock(explicit):
    rt=SimpleBodyRuntime.__new__(SimpleBodyRuntime);clock=[100_000_000];seen=[]
    rt._admission_clock=None if explicit else lambda:clock[0]
    def materialize(now):seen.append(('poll',now));clock[0]+=39_000_000
    rt.region_service=SimpleNamespace(poll=materialize,dispatch=lambda now:seen.append(('dispatch',now)))
    rt._poll_regions(100_000_000)
    assert seen==[('poll',100_000_000),('dispatch',100_000_000 if explicit else 139_000_000)]


def test_cycle_submission_reacquires_time_after_all_prior_admission_work():
    import numpy as np
    from teleop_v2.motion import JointState
    rt=SimpleBodyRuntime.__new__(SimpleBodyRuntime);clock=[100_000_000];rt._admission_clock=lambda:clock[0]
    rt._poll_regions=lambda now:clock.__setitem__(0,clock[0]+20_000_000)
    rt._poll_ik=lambda now:clock.__setitem__(0,clock[0]+10_000_000)
    rt._replace_auxiliary=lambda now:clock.__setitem__(0,clock[0]+5_000_000)
    intent=SimpleNamespace(stamp='original',sequence=1,source=SimpleNamespace(earliest_ns=100_000_000))
    rt.supervisor=SimpleNamespace(channels={n:SimpleNamespace(latest=intent)for n in('left','right')},_intent_reason=lambda i,now:None)
    jobs=[];worker=SimpleNamespace(ready=SimpleNamespace(is_set=lambda:True),process=SimpleNamespace(exitcode=None),submit=lambda job:jobs.append(job)or True)
    rt.workers={n:worker for n in('left','right')};rt.ik_pending={n:None for n in('left','right')};rt.last_submitted={n:None for n in('left','right')};rt._ik_serial=0
    rt.configuration=SimpleNamespace(identity='config');rt.last_observation=SimpleNamespace(qpos=np.zeros(30));rt.plant=SimpleNamespace(body_qids=np.arange(7,27));rt.body=SimpleNamespace(state=JointState.create(np.zeros(20)))
    rt._ik_context=lambda side:('unchanged',side);rt._record=lambda e:None;rt.stats=dict(jobs=0,maximum_ik_pending=0,offer_refusals=0)
    rt._poll_target_ingress(100_000_000,force=True)
    assert len(jobs)==2
    assert all(job.payload['submitted_ns']==135_000_000 and job.deadline_ns==175_000_000 for job in jobs)
    assert all(p.submitted_ns==135_000_000 for p in rt.ik_pending.values())


@pytest.mark.parametrize('loss',('owned_death','document_loss'))
def test_owned_loss_arriving_during_ordinary_work_is_fenced_before_return(monkeypatch,loss):
    clock=[100_000_000];s,seen,pending,delivered=session(clock,monkeypatch);begun=[];notice=object();pump=s.actions.pump
    s._begin=lambda value:begun.append(value)
    def stalled(packets):
        pump(packets)
        if packets:
            clock[0]+=40_000_000
            if loss=='owned_death':s.watch.death=lambda:notice
            else:s._document_notice=lambda now:notice
    s.actions.pump=stalled;s.poll_health(clock[0])
    assert begun==[notice]
    assert [kw for _,kw in seen]==[dict(inputs_only=True)]
