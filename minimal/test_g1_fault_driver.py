"""Synthetic controls only: no real processes, signals, plant or authority."""
from dataclasses import dataclass
from types import SimpleNamespace
import signal
import pytest
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from g1_fault_driver import validate_owned,inject_owned,FeedbackWithholder

def inventory():
 unit='teleop-v2-owner-'+32*'a'+'.service'; group='/test/'+unit
 owner=dict(pid=101,parent_pid=99,starttime_ticks=12,cgroup=group)
 child=dict(pid=102,parent_pid=101,starttime_ticks=13,cgroup=group)
 return dict(schema='minimal-owned-fault-inventory-v1',unit=unit,owner=owner,children=[dict(role='ik-left',**child)]),{101:owner,102:child}

def test_stale_pid_and_foreign_cgroup_never_signal():
 for field,value in [('starttime_ticks',14),('cgroup','/foreign'),('parent_pid',777)]:
  inv,rows=inventory();rows[102]=dict(rows[102],**{field:value});called=[]
  with pytest.raises(ValueError):inject_owned(inv,'ik-left','KILL',identity_reader=rows.__getitem__,pidfd_open=lambda p:called.append(p))
  assert called==[]

def test_identity_race_after_pidfd_open_is_rejected_and_closed():
 inv,rows=inventory();signals=[];closed=[]
 def opened(pid):rows[pid]=dict(rows[pid],starttime_ticks=99);return 8
 with pytest.raises(ValueError):inject_owned(inv,'ik-left','KILL',identity_reader=rows.__getitem__,pidfd_open=opened,pidfd_send=lambda *x:signals.append(x),close=closed.append)
 assert signals==[] and closed==[8]

def test_stall_resumes_even_when_wait_fails():
 inv,rows=inventory();signals=[];closed=[]
 def fail(_):raise RuntimeError('interrupted bounded wait')
 with pytest.raises(RuntimeError):inject_owned(inv,'ik-left','STOP',stall_ms=100,identity_reader=rows.__getitem__,pidfd_open=lambda p:8,pidfd_send=lambda fd,s:signals.append(s),close=closed.append,sleeper=fail)
 assert signals==[signal.SIGSTOP,signal.SIGCONT] and closed==[8]

def test_kill_requires_observed_death_and_never_resumes():
 inv,rows=inventory();signals=[]
 result=inject_owned(inv,'ik-left','KILL',identity_reader=rows.__getitem__,pidfd_open=lambda p:8,pidfd_send=lambda fd,s:signals.append(s),close=lambda fd:None,dead_wait=lambda fd:True)
 assert signals==[signal.SIGKILL] and result['observed_dead_ns']>=result['injected_ns']

@dataclass
class Observation:
 channel:str
 source_ns:int
 field_times:dict
 position:tuple=(1.,)

def test_feedback_drop_preserves_original_times_peer_and_no_authority_rearm():
 now=[100];delivered=[]
 left=Observation('left',9,{'position':9,'velocity':8});right=Observation('right',10,{'position':10})
 original=lambda o,t:delivered.append((o,t)) or True
 sup=SimpleNamespace(observe=original,channels={'left':SimpleNamespace(observation=left)},enabled=False,grabbed=False)
 w=FeedbackWithholder(sup,clock=lambda:now[0]);w.begin()
 assert sup.observe(left,200) is False and sup.observe(right,201) is True
 assert w.rows[0]['original']['source_ns']==9 and w.rows[0]['original']['field_times']==left.field_times
 assert delivered==[(right,201)]
 now[0]+=1_000_000_000
 assert sup.observe(left,202) is True and sup.observe is original
 assert not sup.enabled and not sup.grabbed and delivered[-1]==(left,202)

def test_feedback_owner_poll_performs_no_filesystem_or_compression(monkeypatch):
 import queue
 from g1_fault_driver import FeedbackFaultHook
 now=[100];left=Observation('left',9,{'position':9});sup=SimpleNamespace(observe=lambda o,t:True,channels={'left':SimpleNamespace(observation=left)})
 h=FeedbackFaultHook.__new__(FeedbackFaultHook);h.started=False;h.pending=queue.Queue(1);h.receipts=queue.Queue(1);h.plan_sha256='test';h.withholder=FeedbackWithholder(sup,clock=lambda:now[0]);h.pending.put_nowait('trigger')
 def forbidden(*a,**k):raise AssertionError('filesystem in owner poll')
 for name in ('read_bytes','read_text','exists','open','mkdir'):monkeypatch.setattr(Path,name,forbidden)
 h.poll();assert h.started and h.receipts.get_nowait()['scenario']=='feedback-loss'
 now[0]+=1_000_000_000;h.poll();assert h.withholder.original is None

def test_feedback_second_fault_cannot_rearm():
 sup=SimpleNamespace(observe=lambda o,t:True,channels={'left':SimpleNamespace(observation=Observation('left',9,{}))})
 w=FeedbackWithholder(sup,clock=lambda:1);w.begin();w.close()
 with pytest.raises(ValueError,match='single_feedback_fault'):w.begin()

def test_stalls_cannot_signal_nonworker_owned_roles():
 inv,rows=inventory();called=[]
 with pytest.raises(ValueError,match='scoped_arm_worker_stall_only'):inject_owned(inv,'renderer','STOP',stall_ms=100,identity_reader=rows.__getitem__,pidfd_open=lambda p:called.append(p))
 assert called==[]
