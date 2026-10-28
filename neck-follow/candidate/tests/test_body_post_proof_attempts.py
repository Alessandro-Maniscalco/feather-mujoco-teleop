"""Completed proof diagnostics survive later refusal; they grant no motion."""
import time
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_batch import GroupTarget
from teleop_v2.body_planning import planning_factory
from teleop_v2.workers import _attempt_diagnostics
from test_body_pre_advance_retirement import cfg,inputs

@pytest.mark.parametrize("failure",["wheel_refused","final_deadline"])
def test_completed_full_body_attempts_are_retained_after_later_refusal(cfg,monkeypatch,failure):
    import teleop_v2.body_planning as module
    with BodyRuntime(cfg,workers=False) as r:
        submitted=r.last_observation.sample_ns
        snap=r.body.snapshot(submitted,.04);ws=r.wheels.snapshot(submitted,.04)
        compute=planning_factory(cfg,"body");deadline=time.monotonic_ns()+500_000_000
        payload=dict(references=dict(snap.contexts),submitted_ns=submitted,delay_s=.04,
            deadline_ns=deadline,qpos=r.last_observation.qpos.copy(),
            targets={"head":GroupTarget("position",tuple(float(x)for x in r.body.state.position[14:16]),.08)})
        if failure=="wheel_refused":
            payload.update(wheel_snapshot=ws,wheel_velocity=(.01,.01,.01),wheel_ordinary_s=.08)
            monkeypatch.setattr(module.WheelPlanner,"propose",lambda *a,**kw:None)
        else:
            propose=module.BodyBatchPlanner.propose
            def completed(self,*args,**kwargs):
                result=propose(self,*args,**kwargs)
                assert result and all(p.certificate.accepted for p in result)
                monkeypatch.setattr(module.time,"monotonic_ns",lambda:deadline)
                return result
            monkeypatch.setattr(module.BodyBatchPlanner,"propose",completed)
        result=compute(payload)
        assert result["accepted"] is False and "plans" not in result
        assert result["reason"]==("finite_wheel_proposal_rejected" if failure=="wheel_refused" else "worker_deadline")
        diagnostic=_attempt_diagnostics(result,deadline)
        assert diagnostic["status"]=="retained" and diagnostic["rows"]
        assert diagnostic["rows"][-1]["reason"]=="certified_reference_and_brake_enclosure"
        assert all(row["deadline_ns"]<=deadline for row in diagnostic["rows"])
        assert "native_curves_and_complete_body_proof" in compute.stage_times
