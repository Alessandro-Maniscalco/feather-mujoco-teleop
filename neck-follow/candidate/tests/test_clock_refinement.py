"""Conservative asymmetric clock renewal, original expiry and clock faults."""
from contextlib import nullcontext
import random
import pytest
from teleop_v2.transport import ClockProof

def test_later_broad_exchange_preserves_narrow_knowledge_without_renewing_input():
    a=ClockProof('browser',1_000_000_000,1_001_000_000,2_000_000_000,3_000_000_000)
    b=ClockProof('browser',950_000_000,1_050_000_000,2_250_000_000,3_250_000_000)
    refined=b.refine(a)
    assert (refined.offset_lower_ns,refined.offset_upper_ns)==(999_975_000,1_001_025_000)
    assert refined.established_ns==b.established_ns and refined.expires_ns==b.expires_ns
    source=1_200_000_000
    mapped=refined.map(source,2_250_000_000)
    assert mapped.original==source
    assert mapped.upper_age(mapped.earliest_ns+200_000_000)==200_000_000
    with pytest.raises(ValueError):refined.bounds(source,b.expires_ns+1)

@pytest.mark.parametrize('rate',[0,1,100,10000])
def test_bounded_true_clock_remains_inside_every_refined_interval(rate):
    rng=random.Random(20261018+rate);previous=None;t=2**60
    offset=-5_000_000_000
    for _ in range(200):
        delta=rng.randrange(1_000_000,400_000_000)
        max_drift=delta*rate//1_000_000
        offset+=rng.randint(-max_drift,max_drift);t+=delta
        raw=ClockProof('epoch',offset-rng.randrange(1,90_000_000),offset+rng.randrange(1,90_000_000),t,t+1_000_000_000,rate)
        refined=raw.refine(previous)
        assert refined.offset_lower_ns<=offset<=refined.offset_upper_ns
        assert raw.offset_lower_ns<=refined.offset_lower_ns<=refined.offset_upper_ns<=raw.offset_upper_ns
        assert refined.expires_ns==raw.expires_ns
        previous=refined

@pytest.mark.parametrize('mutation',['epoch','rate','replay','reorder','conflict','wrong_type'])
def test_incompatible_evidence_rejects_instead_of_selecting_convenient_interval(mutation):
    a=ClockProof('e',100,200,1000,2000,100)
    values=['e',100,200,1500,2500,100]
    if mutation=='epoch':values[0]='other'
    elif mutation=='rate':values[-1]=101
    elif mutation=='replay':values[3]=1000
    elif mutation=='reorder':values[3]=999
    elif mutation=='conflict':values[1:3]=[500,600]
    b=ClockProof(*values)
    with pytest.raises(ValueError):b.refine(object() if mutation=='wrong_type' else a)

def test_expired_interval_does_not_constrain_new_proof_or_enable_old_sample():
    a=ClockProof('e',100,200,1000,2000,100)
    b=ClockProof('e',500,600,2001,3001,100)
    assert b.refine(a) is b
    assert b.refine(None) is b
    with pytest.raises(ValueError):a.map(1,2001)

def test_browser_owner_latches_conflicting_clock_and_cannot_fallback_to_broad_proof(monkeypatch):
    import sys
    from pathlib import Path
    from collections import deque
    from types import SimpleNamespace
    from queue import Empty
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
    import browser_actions
    from teleop_v2.operator_link import ClockExchange
    receipts=deque([ClockExchange('first','browser',1000,900,901,1101),
                    ClockExchange('conflict','browser',2000,1000,1001,2101),
                    ClockExchange('later','browser',3000,2800,2801,3101)])
    health=[]
    class Transport:
        def take_browser_clock_receipt(self):
            if not receipts:raise Empty
            return receipts.popleft()
    s=SimpleNamespace(source_clock_rate_bound_ppm=100,set_health=lambda now,**kw:health.append(kw['clock_valid']))
    owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions)
    owner.runtime=SimpleNamespace(supervisor=s)
    owner.route=SimpleNamespace(transport=Transport(),take_control_events=lambda:[])
    owner.proof=None;owner._clock_failed=False;owner.rows=[];owner.closed=False
    owner.counts=dict(clock_proofs=0,clock_conflicts=0)
    owner.dispatcher=SimpleNamespace(tick=lambda now:None,ingress_policy=None,
        ingress_batch=lambda clock:nullcontext())
    monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:3200)
    for _ in range(4):owner.pump([])
    assert health==[True,False,False,False]
    assert owner.proof is None and owner._clock_failed
    assert owner.counts==dict(clock_proofs=1,clock_conflicts=2)
    assert [r['kind'] for r in owner.rows]==['clock_proof','clock_rejected','clock_rejected']

def test_saved_course_clock_intervals_do_not_fabricate_fresh_input():
    # Original timestamps retained from the203.08ms premature-lease case.
    prior=ClockProof('browser',1725257011533709,1725257018944521,1725263948293952,1725264948293952,100)
    raw=ClockProof('browser',1725256972948229,1725257031090804,1725264214884979,1725265214884979,100)
    refined=raw.refine(prior)
    original=7258099999;admitted=1725264313561642;next_dispatch=1725264434120699
    unrefined_source=raw.map(original,admitted)
    refined_source=refined.map(original,admitted)
    assert unrefined_source.upper_age(next_dispatch)>=200_000_000
    assert refined_source.upper_age(next_dispatch)<200_000_000
    assert refined_source.original==unrefined_source.original==original
    assert refined_source.proof_expires_ns==raw.expires_ns
    # Even narrowed evidence still expires exactly at its original200ms age.
    assert refined_source.upper_age(refined_source.earliest_ns+200_000_000)==200_000_000
