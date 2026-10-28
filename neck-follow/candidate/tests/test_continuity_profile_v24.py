"""Selected continuity policies are explicit; malformed profiles fail before control."""
import copy,json
import pytest
from teleop_v2.model import SimulationProfile,PROJECT
from teleop_v2.timing_policy import motor_off_budget
from teleop_v2.body_dynamics import DynamicsLimits
PROFILE=PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-group1-statev2-roll-v070-head60-arm80-hb50-burst5-nonblocking-prospective.json'


def test_current_continuity_contract_is_explicit_and_old_dynamics_remains():
    p=SimulationProfile.load(PROFILE)
    assert p.raw['operator_presentation_publication_policy']=='changed_frame_immediate_v2'
    assert motor_off_budget(p.raw)==100_000_000
    old=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-proportional-wheels-jerk480-root120-prospective.json')
    new=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json')
    from dataclasses import asdict
    a,b=asdict(old),asdict(new);assert a['root'].pop('linear_jerk_m_s3')==16.
    assert b['root'].pop('linear_jerk_m_s3')==24.;assert a==b


@pytest.mark.parametrize('key,value',[
    ('operator_presentation_publication_policy','unknown'),
    ('operator_presentation_publication_policy',True),
    ('motor_off_timing_policy','unknown'),('motor_off_timing_policy',None),
    ('motor_off_work_budget_s',True),('motor_off_work_budget_s',.10001),
    ('motor_off_work_budget_s',1),('motor_off_work_budget_s',None)])
def test_malformed_continuity_profile_cannot_open_owner(tmp_path,key,value):
    raw=copy.deepcopy(SimulationProfile.load(PROFILE).raw);raw[key]=value
    p=tmp_path/'bad.json';p.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(p)
