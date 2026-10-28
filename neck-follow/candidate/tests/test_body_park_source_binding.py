"""Local park adopts operation authority rather than stale ordinary source metadata."""
from dataclasses import replace
import time
import pytest
from types import SimpleNamespace
from teleop_v2.body_runtime import PendingBodyJob
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_groups import INDICES
from teleop_v2.domain import SourceTime
from test_body_runtime import configuration,inputs,OwnerRig


def test_actual_park_plan_adoption_replaces_only_its_ordinary_source_bindings(configuration):
    rig=OwnerRig(replace(configuration,park_activation_cycles=2))
    try:
        try:rig.enable()
        except AssertionError:
            events=[e for e in rig.runtime.events if e['kind']=='body_enable_hold_proof']
            pytest.fail(str([{k:(v.reason if k=='certificate'else v)for k,v in e.items()if k in('accepted','elapsed_ns','certificate')}for e in events]))
        rig.disable();r=rig.runtime;now=rig.now
        old=SourceTime('xr',now-10_000_000,now-9_000_000,now+1_000_000_000,original_ns=2**60+123)
        # Only old diagnostic bindings are seeded; no old pose or actuation is
        # injected. A legitimate same-park target is proved and admitted below.
        for name in ('left','right','head','torso','steering'):r.committed_sources[name]=old
        snapshot=r.body.snapshot(now,.06);wheels=r.wheels.snapshot(now,.06)
        targets={n:GroupTarget('position',tuple(float(x)for x in r.plant.park_position[INDICES[n]]),.2)for n in('left','right','head','torso')}
        deadline=r.operations.operation.deadline_ns;deadlines={n:deadline for n in targets}
        planner=BodyBatchPlanner(r.geometry,r.body_profile)
        # Pure computation has a diagnostic wall allowance. Rig protocol time
        # and synthetic worker timestamps model admission, not real-time cost.
        plans=planner.propose(dict(snapshot.contexts),targets,r.last_observation.qpos,
            submitted_ns=now,delay_s=.06,deadline_ns=time.monotonic_ns()+500_000_000)
        assert plans is not None
        rig.advance(2);assert r.operations.parking
        r.pending=PendingBodyJob('park:source-test','park',snapshot,wheels,now,now+60_000_000,
            now+90_000_000,r._context(),deadlines,{}, {},None)
        result=SimpleNamespace(identity='park:source-test',deadline_ns=now+60_000_000,
            started_ns=now,finished_ns=now+1_000_000,error=None,payload=dict(accepted=True,plans=plans,wheels=None))
        assert r._admit(result,rig.now),list(r.events)[-3:]
        assert all(r.committed_sources[n]is None for n in targets)
        assert r.committed_sources['steering']is old
        assert r.last_commit_identity=='park:source-test'
    finally:rig.close()
