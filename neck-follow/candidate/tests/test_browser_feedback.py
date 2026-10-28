"""Actual feedback producer/validator boundary, with deterministic observations."""
from pathlib import Path
from types import SimpleNamespace
import sys,threading
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from browser_actions import BrowserActions
from session_data import SessionData
from owner_heap import FrozenHistory
from teleop_v2.operator_link import feedback
from test_candidate_runtime import rig

@pytest.mark.parametrize('stop_latched',[False,True])
def test_real_feedback_producer_obeys_strict_wire_schema_and_preserves_original_observation(stop_latched):
    r,_=rig();r.supervisor.stop_latched=stop_latched;packets=[]
    class Endpoint:
        def offer_operator_feedback(self,raw):packets.append(feedback(raw))
    route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')),transport=Endpoint())
    owner=BrowserActions(r,route)
    assert owner.bootstrap['stop_latched']is stop_latched
    owner.feedback();assert len(packets)==1
    assert packets[0]['original_ns']==r.last_observation.sample_ns
    assert packets[0]['observation_sequence']==r.observation_sequence
    assert packets[0]['stamp']['session_epoch']==r.supervisor.session_epoch
    assert 'stop_latched'not in packets[0]
    owner.retire();owner.feedback();assert len(packets)==1

@pytest.mark.parametrize('failure',[ValueError,RuntimeError,OSError])
def test_feedback_adapter_failure_retracts_health_and_returns_to_executor(failure):
    r,_=rig()
    class Actions:
        closed=False
        def feedback(self):raise failure('controlled adapter fault')
        def retire(self):self.closed=True
    owner=SessionData.__new__(SessionData)
    owner.owner_thread=threading.get_ident();owner.runtime=r;owner.closed=False;owner.phase='active'
    owner.route=SimpleNamespace(retired=False);owner.actions=Actions()
    owner.rows=FrozenHistory(max_records=5,max_record_bytes=4096,max_total_bytes=8192)
    owner.feedback()
    assert owner.phase=='blocked'and not r.supervisor.healthy and r._non_timing_fault
    assert r._guard_latched=={'external_health'}
    assert owner.route.retired and owner.actions.closed
    assert owner.rows[0]['reason']=='feedback_adapter_'+failure.__name__
