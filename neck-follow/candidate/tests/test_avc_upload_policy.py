"""A pixel-upload implementation choice cannot silently apply to another codec."""
import json
import pytest
from teleop_v2.model import PROJECT, SimulationProfile


@pytest.mark.parametrize('policy', [None, True, 1, 'bitmap', 'off_main_rgba_v1'])
def test_unknown_upload_policy_rejects(tmp_path, policy):
    raw=json.loads((PROJECT/'profiles/normal-teleop-owner40-reserve80-longpoll-v1-prospective.json').read_text())
    raw['operator_avc_upload_policy']=policy
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='avc_upload_policy'):SimulationProfile.load(path)


@pytest.mark.parametrize('policy', ['direct_video_frame_v1','owned_rgba_v1'])
@pytest.mark.parametrize('codec', [None,'annexb_intra_h264_16m_v1'])
def test_upload_policy_requires_its_exact_codec(tmp_path, policy, codec):
    raw=json.loads((PROJECT/'profiles/normal-teleop-owner40-reserve80-longpoll-v1-prospective.json').read_text())
    raw['operator_avc_upload_policy']=policy
    if codec is None:raw.pop('operator_media_codec')
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    if codec is None:
        with pytest.raises(ValueError,match='avc_upload_policy'):SimulationProfile.load(path)
    else:assert SimulationProfile.load(path).raw['operator_avc_upload_policy']==policy
