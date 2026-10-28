"""Fresh measured-hold adoption needs its own complete geometric proof."""
from dataclasses import replace
import hashlib,json,time
from pathlib import Path
import numpy as np
import pytest
from test_body_runtime import configuration,inputs,OwnerRig


def test_enable_rebinds_complete_certificate_to_the_new_measured_hold(configuration):
    rig=OwnerRig(configuration)
    try:
        old=rig.runtime.certificate
        rig.enable()
        current=rig.runtime.certificate
        assert current is not old
        assert current.accepted
        assert np.array_equal(current.origin_qpos,rig.runtime.plant.data.qpos)
        assert rig.runtime.validator.drift_valid(current,rig.runtime.plant.data.qpos,
                                               rig.runtime.body.state.position)
    finally:rig.close()


@pytest.mark.parametrize('policy',['full_state_rest_v1','rolling_planar_speed_v1'])
def test_enable_and_reenable_preserve_the_declared_base_policy(configuration,tmp_path,policy):
    profile=Path(configuration.files[0][0]);raw=json.loads(profile.read_text())
    if policy=='full_state_rest_v1':raw.pop('base_steering_entry_policy',None)
    else:raw['base_steering_entry_policy']=policy
    declared=tmp_path/'base-policy.json';declared.write_text(json.dumps(raw))
    cfg=replace(configuration,files=((str(declared),hashlib.sha256(declared.read_bytes()).hexdigest()),*configuration.files[1:]))
    rig=OwnerRig(cfg)
    try:
        initial=rig.runtime.base
        assert initial.stop_policy==policy
        rig.enable()
        first=rig.runtime.base
        assert first is not initial and first.stop_policy==policy
        rig.disable();rig.state('y',False);rig.advance(20)
        assert rig.runtime.operations.phase=='parked_disabled'
        assert rig.state('y',True).reason=='enable_acknowledged'
        assert rig.runtime.base is not first and rig.runtime.base.stop_policy==policy
    finally:rig.close()


@pytest.mark.parametrize('failure',['rejected','foreign_origin','late','exception'])
def test_failed_enable_proof_preserves_off_state_and_old_reference(configuration,monkeypatch,failure):
    rig=OwnerRig(configuration)
    try:
        rig.advance(20);assert rig.state('y',False).accepted
        runtime=rig.runtime;old=runtime.certificate;body=runtime.body;wheels=runtime.wheels
        original=runtime.plant.data.qpos.copy();validate=runtime.validator.validate_scheduled
        def injected(*args,**kwargs):
            if failure=='exception':raise TimeoutError('declared_test_proof_stall')
            certificate=validate(*args,**kwargs)
            assert certificate.accepted
            if failure=='rejected':return replace(certificate,accepted=False,reason='declared_test_collision')
            if failure=='foreign_origin':
                wrong=certificate.origin_qpos.copy();wrong[0]+=.01
                return replace(certificate,origin_qpos=wrong)
            # Exceed both explicit preparation budgets (legacy10ms/current20ms).
            # The functional fixture now selects16/20ms;12ms is not late there.
            time.sleep(.025)
            return certificate
        monkeypatch.setattr(runtime.validator,'validate_scheduled',injected)
        ack=rig.state('y',True)
        assert not ack.accepted and ack.reason=='enable_rejected'
        assert runtime.certificate is old and runtime.body is body and runtime.wheels is wheels
        assert not runtime.plant.support_enabled and not rig.s.operator_enabled
        assert np.array_equal(original,runtime.plant.data.qpos)
        assert np.all(runtime.plant.data.actuator_force==0)
    finally:rig.close()
