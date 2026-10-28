"""Compare the simple END refresh with the preserved full-forward path."""
from pathlib import Path
import sys,time
sys.path.insert(0,str(Path(__file__).resolve().parent))
import numpy as np
from runtime import configuration
from test_runtime import CANDIDATE
from teleop_v2.motion import JointState
from teleop_v2.target_references import TargetBodyReferences,TargetWheelReferences


def test_simple_end_refresh_retains_exact_full_forward_dynamics():
    cfg=configuration(CANDIDATE);_,profile,dynamics,_=cfg.load()
    actual=cfg.plant();baseline=cfg.plant()
    # This preserved policy takes the original full-forward END branch.
    # Compare within its stricter derivative limits, without changing controls.
    baseline.reference_constraint_policy='full_numerical_v1'
    for _ in range(120):
        a=actual.step();b=baseline.step()
    assert actual.enable_support() and baseline.enable_support()
    body=TargetBodyReferences(JointState.create(a.body.position),profile,enforce_brake_envelope=False)
    wheels=TargetWheelReferences(JointState.create(a.wheels.position),dynamics.wheels,enforce_brake_envelope=False)
    now=time.monotonic_ns();deadline=now+20_000_000_000
    for name,delta in [('left',[.05,0,0,-.10,0,0,0]),('right',[-.05,0,0,.10,0,0,0]),('head',[.04,-.08]),('torso',[.005])]:
        from teleop_v2.body_groups import INDICES
        body.replace(name,body.state.position[INDICES[name]]+delta,deadline,now)
    wheels.replace([.1,.1,.1],deadline,now)
    for _ in range(120):
        start,wstart=body.state,wheels.state
        end,wend=body.preview(time.monotonic_ns()),wheels.preview(time.monotonic_ns())
        a=actual.advance_interval(start,end,wstart,wend)
        b=baseline.advance_interval(start,end,wstart,wend)
        for field in ('qpos','qvel','qacc','actuator_force','ctrl'):
            np.testing.assert_array_equal(getattr(actual.data,field),getattr(baseline.data,field),err_msg=field)
        assert a.original.revision==b.original.revision
        np.testing.assert_array_equal(a.body_effort,b.body_effort)
        np.testing.assert_array_equal(a.wheel_effort,b.wheel_effort)
        body.adopt(a.original.sample_ns);wheels.adopt(a.original.sample_ns)
