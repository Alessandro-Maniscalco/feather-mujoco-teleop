"""Controlled-clock regression for G4 original resource sampling."""
import pytest
import g4_runner as runner

class Clock:
    def __init__(self): self.now=0.0
    def read(self): return self.now
    def sleep(self,seconds):
        assert seconds>0
        self.now+=seconds

class Process:
    def __init__(self,clock,exit_at): self.clock=clock; self.exit_at=exit_at
    def poll(self): return 0 if self.clock.now>=self.exit_at else None

def wait(clock,process,sample,deadline=8000,cap=7382,cadence=None):
    return runner.wait_until_exit(process,deadline=deadline,sample=sample,
        max_observations=cap,deadline_reason='deadline',clock=clock.read,
        sleep=clock.sleep,cadence=cadence)

def test_full_duration_actual_collection_cost_and_reader_gates(tmp_path,monkeypatch):
    from test_g4_resources import read_fixture
    # Preserve the recorded mean collection cost; original timestamps remain real
    # controlled completion times, never synthesized by the production runner.
    c=Clock();stamps=[]
    def sample():
        c.now+=0.040277674364665915
        stamps.append(c.now)
    count=wait(c,Process(c,7350.484),sample)
    assert count==7351 and stamps[-1]-stamps[0]>=7200
    assert max(b-a for a,b in zip(stamps,stamps[1:]))<=2
    assert read_fixture(tmp_path,monkeypatch,count)['rows']==count

def test_no_catchup_after_overrun_and_real_gap_is_not_hidden():
    c=Clock();starts=[];ends=[]
    def sample():
        starts.append(c.now)
        c.now+=2.4 if len(starts)==1 else .1
        ends.append(c.now)
    wait(c,Process(c,5.5),sample)
    assert starts==[0,3,4,5]
    assert max(b-a for a,b in zip(ends,ends[1:]))<2

def test_slow_later_collection_remains_a_reader_visible_gap():
    c=Clock();starts=[];ends=[]
    def sample():
        starts.append(c.now)
        c.now+=2.5 if len(starts)==2 else .1
        ends.append(c.now)
    wait(c,Process(c,6.5),sample)
    assert starts==[0,1,4,5,6]
    assert ends[1]-ends[0]>2

def test_shared_handoff_keeps_phase_and_skips_missed_slots():
    c=Clock();cadence={};starts=[]
    def sample(): starts.append(c.now);c.now+=.04
    assert wait(c,Process(c,2.2),sample,cadence=cadence)==3
    # Handoff work crosses two scheduled slots; neither is replayed.
    c.now=5.2
    assert wait(c,Process(c,7.1),sample,cadence=cadence)==2
    assert starts==[0,1,2,6,7]

def test_deadline_still_fails_without_sampling_at_deadline():
    c=Clock();starts=[]
    with pytest.raises(ValueError,match='deadline'):
        wait(c,Process(c,10),lambda:starts.append(c.now),deadline=2.5)
    assert starts==[0,1,2] and c.now==2.5

def test_exit_during_sleep_or_sample_produces_no_extra_row():
    c=Clock();starts=[]
    assert wait(c,Process(c,.5),lambda:starts.append(c.now))==1
    assert starts==[0]
    c=Clock();starts=[]
    def slow(): starts.append(c.now);c.now+=.6
    assert wait(c,Process(c,.5),slow)==1
    assert starts==[0]

def test_observation_cap_still_fails_on_original_overage():
    c=Clock();starts=[]
    with pytest.raises(ValueError,match='bounded_original_resource_observations'):
        wait(c,Process(c,10),lambda:starts.append(c.now),cap=2)
    assert starts==[0,1,2]

def test_late_wakeup_samples_once_then_skips_missed_slots():
    c=Clock();starts=[];first=[True]
    def sleep(seconds):
        c.now+=seconds+(2.2 if first.pop() else 0) if first else seconds
    def sample(): starts.append(c.now);c.now+=.04
    count=runner.wait_until_exit(Process(c,5.1),deadline=10,sample=sample,
        max_observations=10,deadline_reason='deadline',clock=c.read,sleep=sleep)
    assert count==4 and starts==[0,3.2,4,5]
