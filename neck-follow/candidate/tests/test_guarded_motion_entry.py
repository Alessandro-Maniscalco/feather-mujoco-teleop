"""Explicit launch seam; old configuration identities and numerical bytes stay fixed."""
from dataclasses import asdict,replace
from pathlib import Path
import hashlib,json,sys
import pytest
from test_simple_body_runtime import configuration
APP=next(p/"operator-app"for p in(Path(__file__).parents[2],Path(__file__).parents[3])if(p/"operator-app").is_dir())
sys.path.insert(0,str(APP))
import body_entry

def raw(configuration):return json.loads(json.dumps(asdict(configuration)))
def write(tmp_path,j):
    p=tmp_path/"configuration.json";p.write_text(json.dumps(j));return p
def test_legacy_default_identity_byte_algorithm_unchanged(configuration):
    old=replace(configuration,motion_policy="certified_segments_v1")
    from teleop_v2.wheel_geometry import POLICY
    j=asdict(old);j.pop("motion_policy")
    record=dict(schema="prospective-complete-body-owner-v1",plant="mujoco-only",
        qualification="NOT_ADMITTED_OPERATOR_PROFILE",configuration=j,
        binding=old.controls.binding,steering="sdk-strict-stop-roll-before-heading-v2",
        scheduling="ordinary-next-cycle-local-park-four-cycles-v1",
        enable_proof="stationary-native-16ms-deadline-20ms-admission-v1",
        feedback="owner-boundaries-plus-exact-2ms-rest-retraction-v1",
        reference="source_and_simulation_budget_v2",wheel_geometry=POLICY,
        head="gravity_pitch_yaw_reference_v2",disable="latched-finite-park-20s-v1")
    expected=hashlib.sha256(json.dumps(record,sort_keys=True,allow_nan=False).encode()).hexdigest()
    assert old.identity==expected and old.identity!=configuration.identity
def test_old_bootstrap_stays_legacy_without_implicit_upgrade(configuration,tmp_path):
    j=raw(configuration);j.pop("motion_policy")
    p=write(tmp_path,j);got=body_entry.load_configuration(p,configuration.files[0][0])
    assert got.motion_policy=="certified_segments_v1"
    assert body_entry.motion_guard_binding(p,got)is None
@pytest.mark.parametrize("fault",("missing","sha","extra","legacy","changedbytes"))
def test_missing_unpinned_or_changed_guard_cannot_select(configuration,tmp_path,fault):
    cert=tmp_path/"region.json";cert.write_text("{}")
    j=raw(configuration);j["motion_guard"]=dict(path=str(cert),sha256=hashlib.sha256(cert.read_bytes()).hexdigest())
    if fault=="missing":j.pop("motion_guard")
    if fault=="sha":j["motion_guard"]["sha256"]="0"*64
    if fault=="extra":j["motion_guard"]["implicit_fallback"]=True
    if fault=="legacy":j["motion_policy"]="certified_segments_v1"
    if fault=="changedbytes":cert.write_text('{"changed":true}')
    p=write(tmp_path,j)
    with pytest.raises(ValueError):
        c=body_entry.load_configuration(p,configuration.files[0][0]);body_entry.motion_guard_binding(p,c)
def test_separate_exact_guard_pin_not_part_of_configuration_hash(configuration,tmp_path):
    cert=tmp_path/"region.json";cert.write_text("{}")
    j=raw(configuration);j["motion_guard"]=dict(path=str(cert),sha256=hashlib.sha256(cert.read_bytes()).hexdigest())
    p=write(tmp_path,j);got=body_entry.load_configuration(p,configuration.files[0][0])
    assert got.identity==configuration.identity
    assert body_entry.motion_guard_binding(p,got)==j["motion_guard"]
