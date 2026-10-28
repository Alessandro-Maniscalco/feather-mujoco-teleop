"""Position IK has no numerical-only data producer or mutable rate history.

Real disabled MuJoCo construction only: workers=False, no physics, no service.
The independent original wire-window capability and all admission rules remain.
"""
from dataclasses import replace
from types import SimpleNamespace
import pytest

from test_body_plant import inputs
from test_body_runtime import configuration
import teleop_v2.body_runtime as body_runtime
from teleop_v2.model import PROJECT
import sys
sys.path.insert(0,str(PROJECT/'tools'))
import browser_actions


@pytest.mark.parametrize('policy',('ik_position_v1','resolved_rate_v1'))
def test_unused_numerical_dependency_removed_without_changing_legacy_or_wire_provenance(configuration,monkeypatch,policy):
    allocations=[]
    original=body_runtime.SourceHistory
    def recorded_history(**kwargs):
        history=original(**kwargs);allocations.append(history);return history
    monkeypatch.setattr(body_runtime,'SourceHistory',recorded_history)
    cfg=replace(configuration,arm_control_policy=policy)
    with body_runtime.BodyRuntime(cfg,workers=False) as runtime:
        assert runtime.supervisor.connect('operator','isolated-disabled-unit',runtime.last_observation.sample_ns,authenticated=True)
        before=runtime.plant.data.qpos.copy()
        route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='declared-rgb')))
        actions=browser_actions.BrowserActions(runtime,route)
        assert actions.bootstrap['intent_window_policy']=='original_browser_intent_window_v1'
        if policy=='ik_position_v1':
            assert 'numerical_history_policy'not in actions.bootstrap
            assert allocations==[] and runtime._source_histories=={}
        else:
            assert actions.bootstrap['numerical_history_policy']=='acquired_grab_pose_samples_v2'
            assert set(runtime._source_histories)=={'left','right'}
            assert tuple(runtime._source_histories.values())==tuple(allocations)
            assert all(h.clock_rate_bound_ppm==100 for h in allocations)
        assert runtime.plant.data.time==0. and runtime.plant.revision==0
        assert not runtime.plant.support_enabled and not runtime.supervisor.operator_enabled
        assert (runtime.plant.data.qpos==before).all()
        assert runtime.stats['substeps']==0 and not runtime.workers


def test_arm_only_runtime_keeps_explicit_numerical_capability_without_body_configuration():
    # Legacy arm-only runtimes have no BodyConfiguration; their rate fitter
    # remains a genuine consumer of the declared numerical samples.
    from test_ingress_history import setup
    rig,*_=setup()
    runtime=SimpleNamespace(supervisor=rig.s,profile=SimpleNamespace(raw={
        'operator_pose_history_policy':'original_browser_intent_window_v1',
        'operator_numerical_history_policy':'acquired_grab_pose_samples_v2'}))
    route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='declared-rgb')))
    actions=browser_actions.BrowserActions(runtime,route)
    assert actions.bootstrap['intent_window_policy']=='original_browser_intent_window_v1'
    assert actions.bootstrap['numerical_history_policy']=='acquired_grab_pose_samples_v2'
    assert 'requires_enable'not in actions.bootstrap
