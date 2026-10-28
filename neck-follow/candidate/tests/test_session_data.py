"""Original process identity and retired callback controls; no motion claim."""
from pathlib import Path
from types import SimpleNamespace
import subprocess,sys,threading,time
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from session_data import OwnedDataWatch,SessionData
from native_route import NativeRoute
from browser_actions import BrowserActions

def test_watch_proves_exact_original_child_death_without_waiting_for_an_sdk_message():
    children=[subprocess.Popen([sys.executable,'-B','-c','import time; time.sleep(10)'])for _ in range(5)]
    route=SimpleNamespace(render=SimpleNamespace(process=children[0]),transport=SimpleNamespace(process=children[1],server=children[2]))
    view=SimpleNamespace(process=children[3],encoder=SimpleNamespace(process=children[4]))
    watch=None
    try:
        watch=OwnedDataWatch(route,view);assert watch.death()is None
        before=time.monotonic_ns();children[2].kill()
        until=time.monotonic()+2;death=None
        while death is None and time.monotonic()<until:death=watch.death();time.sleep(.001)
        assert death['role']=='broker' and death['pid']==children[2].pid
        assert death['registered_ns']<before<=death['observed_dead_ns']
        assert all(p.poll()is None for i,p in enumerate(children)if i!=2)
        watch.close();assert watch.rows==[]
    finally:
        if watch is not None:watch.close()
        for process in children:
            if process.poll()is None:process.kill()
            process.wait(timeout=2)

def test_retired_route_and_action_callbacks_are_inert_even_after_a_new_session_exists():
    r=NativeRoute.__new__(NativeRoute);r.closed=False;r.retired=True
    r.runtime=SimpleNamespace(external_fault=lambda *a:pytest.fail('retired route faulted new session'))
    assert r.poll(10)==([],[])
    a=BrowserActions.__new__(BrowserActions);a.closed=False;a.retire()
    a.runtime=SimpleNamespace(supervisor=property(lambda _:pytest.fail('retired action owner accessed new session')))
    assert a.pump([dict(kind='action',data=b'old')])is None
    assert a.feedback()is None

def test_foreign_thread_cannot_poll_or_close_the_executor_session_owner():
    s=SessionData.__new__(SessionData);s.owner_thread=threading.get_ident();errors=[]
    def foreign():
        for callback in (lambda:s.poll(10),lambda:s.poll_controls(10),s.close):
            try:callback()
            except RuntimeError as error:errors.append(str(error))
    thread=threading.Thread(target=foreign);thread.start();thread.join(2)
    assert errors==['data_session_executor_owner_only']*3


@pytest.mark.parametrize('phase,enabled',[('active',False),('waiting_rest',True),('building',True),('blocked',True)])
def test_end_cycle_read_cannot_build_recover_or_enable(phase,enabled):
    s=SessionData.__new__(SessionData);s.owner_thread=threading.get_ident();s.phase=phase
    s.runtime=SimpleNamespace(supervisor=SimpleNamespace(operator_enabled=enabled))
    s._poll=lambda *args,**kwargs:pytest.fail('end-cycle slot entered startup or recovery')
    s.poll_controls(10)


@pytest.mark.parametrize('phase', ['waiting_rest','backoff','building','blocked'])
def test_substep_health_cannot_advance_recovery(phase):
    s=SessionData.__new__(SessionData);s.owner_thread=threading.get_ident()
    s.closed=False;s.phase=phase
    s.watch=SimpleNamespace(death=lambda:pytest.fail('inactive watch polled'))
    s._poll=lambda *a,**k:pytest.fail('substep advanced recovery')
    s.poll_health(10)


def test_substep_health_only_begins_exact_owned_death_once():
    s=SessionData.__new__(SessionData);s.owner_thread=threading.get_ident()
    s.closed=False;s.phase='active';death={'pid':123,'role':'broker'};seen=[]
    s.watch=SimpleNamespace(death=lambda:death)
    def begin(row):
        assert row is death
        seen.append(row);s.phase='waiting_rest'
    s._begin=begin;s._poll=lambda *a,**k:pytest.fail('substep pumped controls')
    s.poll_health(10);s.poll_health(11)
    assert seen==[death]


def test_substep_health_rejects_foreign_thread():
    s=SessionData.__new__(SessionData);s.owner_thread=threading.get_ident();errors=[]
    def foreign():
        try:s.poll_health(10)
        except RuntimeError as e:errors.append(str(e))
    t=threading.Thread(target=foreign);t.start();t.join(2)
    assert errors==['data_session_executor_owner_only']

@pytest.mark.parametrize('handoff',[None,'shared_native_action_frames_v1'])
def test_rebuild_uses_retained_optics_after_retiring_the_route(monkeypatch,tmp_path,handoff):
    import session_data
    session=SessionData.__new__(SessionData)
    session.closed=False;session.phase='backoff';session.owner_thread=threading.get_ident()
    session.gate=SimpleNamespace(phase='starting',deadline_ns=time.monotonic_ns()+10_000_000_000,new_clock='fresh-clock')
    session.next_attempt_ns=0;session.attempts=0;session.recoveries=0;session.output=tmp_path
    session.runtime=SimpleNamespace(model=SimpleNamespace(xml='<model/>',identity='pinned-model'),period_ns=30_000_000,profile=SimpleNamespace(raw={}))
    # This is the actual retired-route condition. Rebuilding must not reach back
    # into an object the owner has already fenced and handed to cleanup.
    session.data_executor=object();session.action_handoff_policy=handoff;session.video_max_bitrate=3_000_000
    session.route=None;session.retired=SimpleNamespace(transport=SimpleNamespace(collect_close_events=lambda:False));session.camera_mount='nominal-camera';session.render_profile=object()
    session._record=lambda *args,**kwargs:None;captured={}
    def build(output,**kwargs):captured.update(kwargs);return object()
    monkeypatch.setattr(session_data,'DataRebuild',build)
    session._poll(time.monotonic_ns())
    assert session.phase=='building' and captured['camera_mount']==session.camera_mount
    assert captured['render_profile']is session.render_profile and captured['retired']is session.retired
    assert captured.get('action_handoff_policy')==handoff
    assert captured['video_max_bitrate']==3_000_000
