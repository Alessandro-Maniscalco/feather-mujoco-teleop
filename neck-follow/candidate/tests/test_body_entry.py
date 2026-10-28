"""Qualification entry identity checks and actual20+3 runtime readback."""
from dataclasses import asdict,replace
import hashlib,json,sys
from pathlib import Path
import pytest
from teleop_v2.model import PROJECT
sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
from body_entry import load_configuration,required_inputs,validate_manifest,modes,shutdown_rest,shutdown_deadline_ns
from test_body_runtime import configuration,inputs,OwnerRig


@pytest.fixture
def declared(tmp_path,configuration):
    p=tmp_path/'body.json';p.write_text(json.dumps(asdict(configuration)))
    return p,configuration.files[0][0]


def test_exact_configuration_round_trips_but_has_no_admission(declared,configuration):
    p,arm=declared;c=load_configuration(p,arm)
    assert c==configuration and c.identity==configuration.identity
    raw=json.loads(p.read_text());raw['qualified']=True;p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='strict_complete_body'):load_configuration(p,arm)


@pytest.mark.parametrize('omitted',[
    ('arm_control_policy',),('park_activation_cycles',),('root_pose_error_policy',),
    ('disabled_hold_policy',),('scheduling_policy',),('enable_proof_policy',),('actuation_timing_policy',),
    ('arm_control_policy','park_activation_cycles','root_pose_error_policy',
     'disabled_hold_policy','scheduling_policy','enable_proof_policy','actuation_timing_policy')])
def test_independent_legacy_defaults_preserve_exact_identity(declared,configuration,omitted):
    p,arm=declared;raw=json.loads(p.read_text())
    for key in omitted:raw.pop(key)
    p.write_text(json.dumps(raw));loaded=load_configuration(p,arm)
    expected=(replace(configuration,enable_proof_policy='stationary_8ms_10ms_v1')
        if 'enable_proof_policy'in omitted else configuration)
    assert loaded==expected and loaded.identity==expected.identity


def test_partial_upgrade_preserves_explicit_newer_policies_and_requires_base_fields(declared,configuration):
    p,arm=declared
    selected=replace(configuration,arm_control_policy='ik_position_v1',scheduling_policy='end_cycle_bilateral_v1',
        enable_proof_policy='stationary_16ms_20ms_v1',actuation_timing_policy='observed_control_interval_v2')
    raw=asdict(selected);raw.pop('disabled_hold_policy');p.write_text(json.dumps(raw))
    assert load_configuration(p,arm)==selected
    raw.pop('files');p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='strict_complete_body'):load_configuration(p,arm)


@pytest.mark.parametrize('policy',['held_sample_v1','unknown',None,True])
def test_entry_refuses_unqualified_or_malformed_interval_policy(declared,policy):
    p,arm=declared;raw=json.loads(p.read_text());raw['actuation_timing_policy']=policy;p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='input_bytes'):load_configuration(p,arm)


def test_new_interval_policy_has_distinct_configuration_and_plant_identity(configuration):
    revised=replace(configuration,actuation_timing_policy='observed_control_interval_v2')
    assert revised.identity!=configuration.identity
    assert revised.plant().model.identity!=configuration.plant().model.identity


def test_foreign_arm_path_or_changed_configuration_bytes_reject(declared,tmp_path):
    p,arm=declared;other=tmp_path/'arm.json';other.write_bytes(Path(arm).read_bytes())
    with pytest.raises(ValueError,match='match_exactly'):load_configuration(p,other)
    raw=json.loads(p.read_text());raw['files'][1][1]='0'*64;p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='input_bytes'):load_configuration(p,arm)


def test_every_complete_body_profile_native_library_and_configuration_is_pinned(declared):
    p,arm=declared;c=load_configuration(p,arm);paths=required_inputs(p,c)
    manifest={'files':{str(x):hashlib.sha256(x.read_bytes()).hexdigest()for x in paths}}
    validate_manifest(p,c,manifest)
    for source in paths:
        changed={'files':dict(manifest['files'])};changed['files'].pop(str(source))
        with pytest.raises(ValueError,match='not_pinned'):validate_manifest(p,c,changed)


def test_cycle_and_shutdown_read_all_enabled_coordinates(declared):
    p,arm=declared;rig=OwnerRig(load_configuration(p,arm))
    try:
        assert not shutdown_rest(rig.runtime,rig.runtime.last_observation)
        rig.advance(20)
        assert shutdown_rest(rig.runtime,rig.runtime.last_observation)
        assert modes(rig.runtime)==dict.fromkeys(('left','right','head','torso','steering','wheels'),'hold')
        assert shutdown_deadline_ns(rig.runtime)==2_500_000_000
        assert not rig.runtime.qualified
    finally:rig.close()
