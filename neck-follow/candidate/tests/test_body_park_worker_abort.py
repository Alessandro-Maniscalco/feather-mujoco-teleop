"""A failed local-park worker cannot silently leave permission to retry."""
from types import SimpleNamespace
from dataclasses import replace
from pathlib import Path
import hashlib,json
import pytest
from teleop_v2.body_runtime import PendingBodyJob
from test_body_runtime import configuration,inputs,OwnerRig


def test_worker_error_aborts_local_park_with_support_and_no_automatic_retry(configuration):
    rig=OwnerRig(configuration)
    try:
        rig.enable();rig.disable();r=rig.runtime;now=rig.now
        assert r.operations.parking
        r.pending=PendingBodyJob('park:test','park',r.body.snapshot(now,.06),r.wheels.snapshot(now,.06),
            now,now+60_000_000,now+90_000_000,r._context(),{}, {},{},None)
        bad=SimpleNamespace(identity='park:test',deadline_ns=now+60_000_000,started_ns=now,
            finished_ns=now+1,payload=None,error='declared_worker_failure')
        assert not r._admit(bad,now+2)
        assert not r.operations.parking
        assert r.operations.phase=='supported_hold'and r.plant.support_enabled
        assert r.status_label=='Holding'
        assert r.pending is None and r.body.at_rest and r.wheels.at_rest
        ended=[e for e in r.events if e['kind']=='body_operation_ended']
        assert len(ended)==1 and ended[0]['reason']=='park_worker_failed_or_expired'
        assert ended[0]['operation']is r.operations.operation and ended[0]['support_enabled']
        rig.advance(5)
        assert r.operations.phase=='supported_hold'and not rig.s.operator_enabled
    finally:rig.close()


@pytest.mark.parametrize('error,retries,allowed',[('expired_during_work',0,True),('expired_during_work',1,True),
    ('expired_during_work',2,False),('declared_worker_failure',0,False),(None,0,False)])
def test_selected_deadline_retry_is_finite_and_cannot_extend_or_replace_the_park_operation(configuration,tmp_path,error,retries,allowed):
    path=tmp_path/'park-retry.json';raw=json.loads(Path(configuration.files[0][0]).read_text())
    raw['park_deadline_retry_policy']='two_attempts_original_20s_v1';path.write_text(json.dumps(raw))
    cfg=replace(configuration,files=((str(path),hashlib.sha256(path.read_bytes()).hexdigest()),*configuration.files[1:]))
    rig=OwnerRig(cfg)
    try:
        rig.enable();rig.disable();r=rig.runtime;now=rig.now;operation=r.operations.operation
        r._park_retries=retries
        pending=PendingBodyJob('park:deadline','park',r.body.snapshot(now,.06),r.wheels.snapshot(now,.06),
            now,now+60_000_000,now+90_000_000,r._context(),{}, {},{},None)
        r.pending=pending
        late=SimpleNamespace(identity=pending.identity,deadline_ns=pending.worker_deadline_ns,started_ns=now,
            finished_ns=now+60_329_000,payload=None,error=error)
        assert not r._admit(late,now+61_000_000)
        assert r.operations.parking is allowed
        assert r.operations.operation is operation and operation.deadline_ns==operation.admitted_ns+20_000_000_000
        assert r.plant.support_enabled and not rig.s.operator_enabled and r.pending is None
        assert r.body.at_rest and r.wheels.at_rest
        events=[e for e in r.events if e['kind']=='body_park_deadline_retry']
        assert len(events)==int(allowed)
        if allowed:assert events[0]['retry']==retries+1 and r._park_retries<=2
        else:assert r.operations.phase=='supported_hold'
    finally:rig.close()
