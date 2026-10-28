"""Explicit alternative targets and bounded future activation, no G1 count claim."""
from dataclasses import asdict,replace
from pathlib import Path
from types import SimpleNamespace
import hashlib,json,pickle,sys
import numpy as np
import pytest
from teleop_v2.model import PROJECT
from teleop_v2.body_runtime import BodyRuntime,PendingBodyJob
from teleop_v2.body_planning import planning_factory
from test_body_runtime import configuration,inputs
sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
from body_entry import load_configuration


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('policy',['resolved_rate_v1','ik_position_v1'])
def test_saved_feasible_targets_keep_complete_proof_source_and_dimensioned_limits(side,policy):
    # Trusted local fixture bytes are verified before unpickling. Deadline is
    # diagnostic only; these computations cannot authorize a runtime command.
    root=PROJECT/'qualification/fixtures';index=json.loads((root/'body-planning-jobs-v1.json').read_text())
    entry=index['jobs'][side];raw=(root/entry['file']).read_bytes();assert hashlib.sha256(raw).hexdigest()==entry['sha256']
    cp=root/index['configuration'];record=json.loads(cp.read_text())
    assert hashlib.sha256(cp.read_bytes()).hexdigest()==index['configuration_sha256']
    cfg=replace(load_configuration(cp,record['files'][0][0]),arm_control_policy=policy)
    job=pickle.loads(raw);payload=dict(job.payload)
    import time
    compute=planning_factory(cfg,side)
    payload['deadline_ns']=time.monotonic_ns()+500_000_000
    original=pickle.dumps(job,protocol=5);result=compute(payload)
    assert result['accepted'],result
    assert pickle.dumps(job,protocol=5)==original
    plan=result['plans'][0];assert plan.group==side and plan.certificate.accepted
    body=cfg.load()[1]
    assert len(plan.complete_body.axes)==20
    assert plan.certificate.horizon_s==pytest.approx(plan.complete_body.duration)
    _,_,velocity,acceleration,jerk=plan.complete_body.extrema()
    assert np.all(velocity<=body.array('velocity')+1e-9)
    assert np.all(acceleration<=body.reference_acceleration+1e-9)
    assert np.all(jerk<=body.reference_jerk+1e-9)


def test_legacy_default_configuration_keeps_its_original_identity_and_new_choices_are_separate(tmp_path):
    root=PROJECT/'qualification/fixtures';cp=root/'body-planning-configuration-v1.json';raw=json.loads(cp.read_text())
    cfg=load_configuration(cp,raw['files'][0][0])
    assert cfg.arm_control_policy=='resolved_rate_v1'and cfg.park_activation_cycles==1
    assert cfg.identity=='6f0981be7473dd7dc596aa201906a528c9498f90912bfeeb41117df16fded7c9'
    assert replace(cfg,arm_control_policy='ik_position_v1').identity!=cfg.identity
    selected=replace(cfg,root_pose_error_policy='fixed_world_floor_v1')
    selected.load();assert selected.identity!=cfg.identity
    assert selected.geometry(selected.plant().model).proof_identity!=cfg.geometry(cfg.plant().model).proof_identity
    assert replace(cfg,park_activation_cycles=2).identity!=cfg.identity
    assert replace(cfg,park_activation_cycles=4).identity not in(cfg.identity,replace(cfg,park_activation_cycles=2).identity)
    replace(cfg,park_activation_cycles=4).load()
    for key,value in [('root_pose_error_policy','unqualified'),('arm_control_policy','unqualified'),('park_activation_cycles',True),('park_activation_cycles',3)]:
        with pytest.raises(ValueError):replace(cfg,**{key:value}).load()
    p=tmp_path/'explicit.json';p.write_text(json.dumps(asdict(replace(cfg,arm_control_policy='ik_position_v1',park_activation_cycles=2))))
    loaded=load_configuration(p,raw['files'][0][0]);assert loaded.arm_control_policy=='ik_position_v1'and loaded.park_activation_cycles==2


@pytest.mark.parametrize('retire',[False,True])
@pytest.mark.parametrize('cycles',[2,4])
def test_one_early_result_is_kept_immutable_until_exact_activation_and_retirement_fences_it(configuration,retire,cycles):
    with BodyRuntime(configuration,workers=False)as runtime:
        now=runtime.last_observation.sample_ns;calls=[];delay=cycles*30_000_000;steps=cycles*15
        class Deferred:
            identity='test:early'
            def materialize(self):calls.append('materialized');return self
        class Worker:
            result=Deferred()
            def poll_deferred(self):
                result=self.result;self.result=None;return result
            def close(self):pass
        runtime.workers={'body':Worker()}
        pending=PendingBodyJob('test:early','park',runtime.body.snapshot(now,delay/1e9),runtime.wheels.snapshot(now,delay/1e9),
            now,now+delay,now+delay+30_000_000,runtime._context(),{},{},{},None)
        runtime.pending=pending
        # This checks the buffering boundary, not planner/admission authority.
        def admit(result,when):
            assert when==now+delay and runtime.body._step_index==steps
            calls.append('admitted');runtime._retire('test_admission')
        runtime._admit=admit
        runtime._poll(now);assert calls==[]and runtime.pending.deferred_result is not None
        runtime.body._step_index=15;runtime._poll(now+30_000_000);assert calls==[]
        if retire:runtime._retire('declared_test_stop')
        runtime.body._step_index=steps;runtime._poll(now+delay)
        assert calls==([]if retire else['materialized','admitted'])
        assert runtime.pending is None
