"""Complete real proofs retain one bounded attempt and exact worker cutoff."""
from dataclasses import replace
from types import SimpleNamespace
import time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_references import BodyReferences
from teleop_v2.body_polynomial_codec import encode
from test_body_groups import rig,inputs

POLICY='arm_two_cycle_head_half_body_full_v1'

def setup(rig,names):
    single,plant,p,q,state,_=rig;p=replace(p,executor_period_s=.04)
    refs=BodyReferences(state,p,plant.model.identity);now=1_000_000_000;snap=refs.snapshot(now,0.)
    choices={
        'left':(slice(0,7),np.array([.02,0,0,0,0,0,0])),
        'right':(slice(7,14),np.array([.02,0,0,0,0,0,0])),
        'head':(slice(14,16),np.array([.1,-.1])),
        'torso':(slice(16,17),np.array([.005])),
        'steering':(slice(17,20),np.array([.2,-.2,-.3]))}
    targets={n:GroupTarget('position',tuple(float(x)for x in state.position[choices[n][0]]+choices[n][1]),.12)for n in names}
    return BodyBatchPlanner(single.geometry,p,search_policy=POLICY),refs,snap,targets,q,now


def proof_clock(planner,monkeypatch,costs,first_refusal=None):
    """Run actual geometry; control only the outer observed completion instants.

    Each real proof gets a separate bounded500ms numerical allowance. Costs
    describe explicit deterministic scheduling controls, not measured runtime.
    No certificate's geometry/limits are replaced with a fabricated success.
    """
    import teleop_v2.body_batch as module
    clock=SimpleNamespace(now=1_000_000_000,calls=[])
    clock.monotonic_ns=lambda:clock.now
    real=planner.single.validator.validate_scheduled
    def complete(path,origin,*,deadline_ns):
        result=real(path,origin,deadline_ns=time.monotonic_ns()+500_000_000)
        assert result.accepted,result.reason
        clock.calls.append((encode(path),deadline_ns,result))
        clock.now+=costs[min(len(clock.calls)-1,len(costs)-1)]
        if len(clock.calls)==1 and first_refusal:
            result=replace(result,accepted=False,reason=first_refusal)
        return result
    monkeypatch.setattr(module,'time',clock)
    monkeypatch.setattr(planner.single.validator,'validate_scheduled',complete)
    return clock


def propose(planner,snap,targets,q,now,deadline):
    return planner.propose(dict(snap.contexts),targets,q,submitted_ns=now,delay_s=0.,deadline_ns=deadline)


@pytest.mark.parametrize('names',[('left',),('right',),('left','right'),('left','right','head','torso','steering')])
def test_twenty_ms_complete_proof_retains_first_two_cycle_candidate(rig,monkeypatch,names):
    planner,refs,snap,targets,q,now=setup(rig,names)
    clock=proof_clock(planner,monkeypatch,[20_000_000])
    absolute=now+36_000_000;plans=propose(planner,snap,targets,q,now,absolute)
    assert plans is not None,'A complete20ms proof must not be discarded at an artificial14ms boundary'
    assert len(clock.calls)==len(planner.last_attempts)==1
    assert all(p.certificate.accepted and encode(p.complete_body)==clock.calls[0][0]for p in plans)
    assert {p.group:p.ordinary.duration for p in plans if p.group in('left','right')}=={n:.08 for n in names if n in('left','right')}
    for p in plans:
        end=p.scheduled.sample(p.scheduled.duration)
        assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
    # Compute budget does not grant an additional source lease.
    deadlines={p.group:now+30_000_000 for p in plans}
    assert refs.commit_many(plans,snap,now,deadlines)
    for i in range(16):refs.advance(now+(i+1)*2_000_000)
    assert all(refs.mode(n)!='pursuit'and refs.deadline(n)==d for n,d in deadlines.items())


@pytest.mark.parametrize('offset',[-1,0,1])
def test_attempt_boundary_is_strict_and_shorter_complete_fallback_remains(rig,monkeypatch,offset):
    planner,_,snap,targets,q,now=setup(rig,('left',))
    clock=proof_clock(planner,monkeypatch,[28_000_000+offset,1_000_000])
    absolute=now+100_000_000;plans=propose(planner,snap,targets,q,now,absolute)
    assert plans is not None and all(c[2].accepted for c in clock.calls)
    assert clock.calls[0][1]==now+28_000_000
    assert len(clock.calls)==(1 if offset<0 else 2)
    assert plans[0].ordinary.duration==pytest.approx(.08 if offset<0 else .04)
    assert all(a['deadline_ns']<=absolute for a in planner.last_attempts)
    if offset>=0:
        assert planner.last_attempts[0]['reason']=='validation_deadline'
        assert clock.calls[0][0]!=clock.calls[1][0]


@pytest.mark.parametrize('offset',[-1,0,1])
def test_original_worker_cutoff_caps_the_complete_attempt_without_renewal(rig,monkeypatch,offset):
    planner,_,snap,targets,q,now=setup(rig,('left','right','head'))
    clock=proof_clock(planner,monkeypatch,[20_000_000+offset])
    absolute=now+20_000_000;plans=propose(planner,snap,targets,q,now,absolute)
    assert (plans is not None)is(offset<0)
    assert clock.calls[0][1]==absolute and len(clock.calls)==1
    if offset>=0:assert planner.last_attempts[0]['reason']=='validation_deadline'


@pytest.mark.parametrize('reason',['collision_enclosure','joint_or_brake_envelope','reference_derivative_limit'])
def test_rejected_long_graph_never_becomes_permission_and_fatal_refusal_stays_fatal(rig,monkeypatch,reason):
    planner,_,snap,targets,q,now=setup(rig,('left',))
    clock=proof_clock(planner,monkeypatch,[1_000_000],first_refusal=reason)
    plans=propose(planner,snap,targets,q,now,now+36_000_000)
    if reason=='reference_derivative_limit':assert plans is None and len(clock.calls)==1
    else:
        assert plans is not None and plans[0].ordinary.duration==pytest.approx(.04)
        assert encode(plans[0].complete_body)==clock.calls[1][0]!=clock.calls[0][0]


def test_actual_expired_absolute_deadline_never_starts_a_proof(rig,monkeypatch):
    planner,_,snap,targets,q,now=setup(rig,('left','right'))
    def forbidden(*a,**kw):raise AssertionError('Expired work must not start geometry')
    monkeypatch.setattr(planner.single.validator,'validate_scheduled',forbidden)
    assert propose(planner,snap,targets,q,now,time.monotonic_ns()-1)is None
