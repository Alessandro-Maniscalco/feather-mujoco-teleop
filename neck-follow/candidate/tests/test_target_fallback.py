"""Rejected target replacement preserves the exact executing analytic brake."""
import numpy as np
import pytest
from teleop_v2.motion import JointState
from teleop_v2.target_references import TargetExecutor,TargetWheelReferences
from teleop_v2.body_groups import GroupProfile
from test_target_references import profile,ROOT
from teleop_v2.body_dynamics import DynamicsLimits

@pytest.mark.parametrize("advance",(1,20,40))
def test_refused_new_target_resumes_same_fixed_brake_and_elapsed_without_reseed(profile,advance):
    r=TargetExecutor(JointState.create([0.,1.]),GroupProfile(profile,"head"));now=1000000000
    r.replace([.4,1.],now+200000000,now)
    for _ in range(70):r.preview(now+2000000);r.adopt();now+=2000000
    r.brake();path=r._brake
    for _ in range(advance):r.preview(now+2000000);r.adopt();now+=2000000
    elapsed=r._elapsed;expected=path.sample(min(elapsed+.002,path.duration));before=r.state
    r.replace([-.4,1.],now+200000000,now)
    assert r._fallback==(path,elapsed)
    r.preview(now+2000000) # Candidate is never adopted.
    r.brake()
    assert r._brake is path and r._elapsed==elapsed and r.mode=="braking"
    got=r.preview(now+2000000)
    for k in("position","velocity","acceleration"):np.testing.assert_array_equal(getattr(got,k),getattr(expected,k))
    r.adopt()
    for i in range(500):r.preview(now+2000000);r.adopt();now+=2000000
    assert r.mode=="hold"
    np.testing.assert_array_equal(r.state.position,path.sample(path.duration).position)
def test_pure_brake_probe_does_not_mutate_reference_mode_generator_or_elapsed(profile):
    r=TargetExecutor(JointState.create([0.,1.]),GroupProfile(profile,"head"));now=1000000000
    r.replace([.3,1.],now+200000000,now)
    for _ in range(30):r.preview(now+2000000);r.adopt();now+=2000000
    before=r.state;mode=r.mode;elapsed=r._elapsed;candidate=r.preview(now+2000000)
    for _ in range(6):r.preview_brake()
    assert r.state is before and r.mode==mode and r._elapsed==elapsed and r._candidate[1]is candidate
    r.adopt();np.testing.assert_array_equal(r.state.position,candidate.position)
def test_wheel_proposal_carries_current_braked_reference_and_rejection_restores_fixed_path():
    limits=DynamicsLimits.load(ROOT/"profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json").wheels
    r=TargetWheelReferences(JointState.create([0.,0.,0.]),limits);now=1000000000
    r.replace([1.,.5,-.25],now+200000000,now)
    for _ in range(60):r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
    r.brake();path=r.reference._brake
    for _ in range(20):r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
    old=r.state;elapsed=r.reference._elapsed
    r.replace([1.,.5,-.25],now+200000000,now);candidate=r.preview(now+2000000)
    assert np.max(abs(candidate.position-old.position))<.003
    r.brake();assert r.reference._brake is path and r.reference._elapsed==elapsed
    expected=path.sample(min(path.duration,elapsed+.002));got=r.preview(now+2000000)
    for k in("position","velocity","acceleration"):np.testing.assert_array_equal(getattr(got,k),getattr(expected,k))

def test_coupled_missing_region_probes_single_group_before_braking_healthy_peer():
    from test_simple_body_runtime import configuration,context,runtime
    cfg=configuration.__wrapped__();ctx=context.__wrapped__(cfg)
    with runtime(cfg,ctx)as rt:
        left=rt.body.state.position[:7].copy();left[0]+=.02
        head=rt.body.state.position[14:16].copy();head[0]+=.1;now=rt.last_observation.sample_ns
        rt.body.replace("left",left,now+200000000,now);rt.body.replace("head",head,now+200000000,now)
        def assess(current,measured,nxt,**kw):
            d=rt.motion_guard.decision(nxt.velocity[14]==0.)
            if not d.accepted:d.affected_groups=("left","head")
            return d
        rt.motion_guard.assess=assess
        end,_,decision=rt._next_guarded(now+2000000)
        assert decision.accepted and rt.body.mode("left")=="pursuit"and rt.body.mode("head")=="hold"
        assert end.velocity[0]>0 and end.velocity[14]==0
        assert rt.stats["guard_checks"]<=5 and not rt._guard_latched
