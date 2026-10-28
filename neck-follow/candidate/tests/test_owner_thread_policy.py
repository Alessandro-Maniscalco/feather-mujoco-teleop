"""Dedicated owner interpreter policy, original settings and lifetime fencing."""
from pathlib import Path
import subprocess,sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from owner_heap import StartupHeap
@pytest.mark.parametrize('bad',[True,False,0,-1,250000.0,1_000_000,None])
def test_invalid_policy_or_unprepared_close_never_changes_interpreter(bad):
    before=sys.getswitchinterval()
    if bad is None:
        h=StartupHeap('automatic');h.close()
    else:
        with pytest.raises(ValueError,match='declared_owner_thread_interval'):StartupHeap('automatic',thread_switch_interval_ns=bad)
    assert sys.getswitchinterval()==before

def test_policy_requires_disarmed_preparation_and_restores_exact_prior_value():
    original=sys.getswitchinterval();sys.setswitchinterval(.007);observed_prior=sys.getswitchinterval()
    h=StartupHeap('automatic',thread_switch_interval_ns=250_000)
    try:
        with pytest.raises(ValueError):h.prepare(disarmed=False)
        assert sys.getswitchinterval()==observed_prior
        h.prepare(disarmed=True)
        assert sys.getswitchinterval()==.00025 and h.receipt()['thread_interval_active']
        h.close();assert sys.getswitchinterval()==observed_prior
        h.close();assert sys.getswitchinterval()==observed_prior
    finally:
        if not h.closed:h.close()
        sys.setswitchinterval(original)

def test_overlapping_policy_cannot_steal_original_restoration_owner():
    a=StartupHeap('automatic',thread_switch_interval_ns=250_000);b=StartupHeap('automatic',thread_switch_interval_ns=5_000_000);before=sys.getswitchinterval()
    try:
        a.prepare(disarmed=True)
        with pytest.raises(RuntimeError,match='one_dedicated_interpreter'):b.prepare(disarmed=True)
        b.close();assert sys.getswitchinterval()==.00025
    finally:a.close();b.close()
    assert sys.getswitchinterval()==before

def test_drift_is_not_silently_erased_by_close():
    h=StartupHeap('automatic',thread_switch_interval_ns=250_000);before=sys.getswitchinterval()
    try:
        h.prepare(disarmed=True);sys.setswitchinterval(.003)
        with pytest.raises(RuntimeError,match='policy_drift'):h.close()
        assert sys.getswitchinterval()==.003 and not h.closed
    finally:
        sys.setswitchinterval(.00025);h.close()
    assert sys.getswitchinterval()==before

def test_spawned_interpreter_does_not_inherit_parent_thread_policy():
    from teleop_v2.lifetime import register_owned_child
    h=StartupHeap('automatic',thread_switch_interval_ns=250_000)
    try:
        h.prepare(disarmed=True)
        p=subprocess.Popen([sys.executable,'-B','-c','import sys;print(sys.getswitchinterval())'],stdout=subprocess.PIPE,text=True)
        register_owned_child(p,'fresh-interpreter-thread-policy-control')
        out,_=p.communicate(timeout=5);assert p.returncode==0 and float(out)==.005
        assert sys.getswitchinterval()==.00025
    finally:h.close()
