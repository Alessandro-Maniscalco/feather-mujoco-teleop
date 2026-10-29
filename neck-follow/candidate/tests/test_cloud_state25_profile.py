"""Selected cloud cadence crosses the real bootstrap without constructing a plant."""
from pathlib import Path
from types import SimpleNamespace as NS
import json,sys
import pytest
from teleop_v2.model import SimulationProfile
from teleop_v2.domain import Supervisor,INPUT_LIFETIME_NS
from teleop_v2.actions import ActionDispatcher

ROOT=Path(__file__).resolve().parents[1]
CLOUD=ROOT/'profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json'
sys.path.insert(0,str(ROOT/'tools'))
from browser_actions import BrowserActions

def test_selected_cloud_cadence_and_original_freshness():
    profile=SimulationProfile.load(CLOUD)
    assert profile.raw['operator_state_heartbeat_ns']==25_000_000
    assert INPUT_LIFETIME_NS==200_000_000
    assert profile.raw['max_feedback_age_s']==.25
    assert profile.raw['max_video_age_s']==.5
    assert profile.raw['operator_stream_startup_timeout_ms']==350
    assert profile.raw['operator_ordinary_transport_policy']=='ordered-websocket-v1'

def test_current_owner40_siblings_keep_50ms():
    for name in ['normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json',
                 'normal-teleop-owner40-work50-ceiling55-ordered-stream-v1-prospective.json']:
        assert SimulationProfile.load(ROOT/'profiles'/name).raw['operator_state_heartbeat_ns']==50_000_000

@pytest.mark.parametrize('latency_profile_name',['local-v1','wan-mujoco-v1','wan-mujoco-v2'])
def test_real_bootstrap_carries_selected_cadence_and_stays_disabled(latency_profile_name):
    from teleop_v2.latency_profile import latency_profile
    profile=SimulationProfile.load(CLOUD)
    supervisor=Supervisor(robot_id='sim',config_hash='fixture-config',model_hash='fixture-model',
        source_clock_epoch='fixture-browser',plant_clock_epoch='fixture-plant',resolve_capture=lambda _:None,require_enable=True,
        initial_alignment_policy=profile.raw.get('initial_alignment_policy'),latency_profile_name=latency_profile_name)
    assert supervisor.connect('operator','fixture-session',1_000_000_000,authenticated=True)
    runtime=NS(profile=profile,supervisor=supervisor,body_control_api='teleop-body-v1',latency_profile=latency_profile(latency_profile_name),
        configuration=NS(arm_control_policy='ik_position_v1',controls=NS(binding='direct-stick-robot-relative-v1')),
        dispatcher=lambda selection:ActionDispatcher(supervisor,select=selection))
    route=NS(render=NS(profile=NS(identity='fixture-camera')))
    before={side:(channel.grabbed,channel.generation)for side,channel in supervisor.channels.items()}
    actions=BrowserActions(runtime,route)
    assert actions.bootstrap['state_heartbeat_ns']==('50000000' if latency_profile_name!='local-v1' else '25000000')
    assert actions.bootstrap['stamp']['config_hash']==supervisor.config_hash
    assert actions.bootstrap['stream_startup_timeout_ms']==(2000 if latency_profile_name!='local-v1' else 350)
    assert actions.bootstrap['ordinary_transport_policy']=='ordered-websocket-v1'
    assert actions.bootstrap['requires_enable']is True and supervisor.operator_enabled is False
    assert {side:(channel.grabbed,channel.generation)for side,channel in supervisor.channels.items()}==before

@pytest.mark.parametrize('value',[True,'25000000',50_000_001])
def test_invalid_cadence_remains_rejected(tmp_path,value):
    raw=dict(SimulationProfile.load(CLOUD).raw,operator_state_heartbeat_ns=value)
    path=tmp_path/'bad-profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)

@pytest.mark.parametrize('value',[-1,0.0,True,'0',50_000_001])
def test_every_genuine_interval_does_not_relax_typed_range(tmp_path,value):
    raw=dict(SimulationProfile.load(CLOUD).raw,operator_state_heartbeat_ns=value)
    path=tmp_path/'bad-profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)

@pytest.mark.parametrize('field',['max_feedback_age_s','max_video_age_s'])
def test_zero_exception_is_only_genuine_publication_interval(tmp_path,field):
    raw=dict(SimulationProfile.load(CLOUD).raw);raw[field]=0
    path=tmp_path/'bad-profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)
