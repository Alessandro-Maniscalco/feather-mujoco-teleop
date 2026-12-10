import pytest
from feather_teleop_ajux.camera_preview import preview_status, video_settings


def test_camera_preview_cannot_be_robot_feedback_or_motion():
    status = preview_status(20.)
    assert status['source_kind'] == 'physical_preview'
    assert not any(status[key] for key in ('control_eligible','enabled','calibrated','grip_mode',
                                          'physical_extrinsics_qualified','measured_robot_feedback_qualified'))
    assert status['motion_mode'] == 'preview'
    assert status['timestamp_semantics'] == 'sdk_image_start_readout'
    assert preview_status(20.,'camera missing')['reason'] == 'camera missing'
    stereo = preview_status(20., stereo=True)
    assert stereo['stereo_layout'] == 'side_by_side'
    assert stereo['control_eligible'] is False and stereo['enabled'] is False


def test_video_experiments_are_explicit_and_preserve_baseline_defaults():
    assert video_settings({}, True) == (6_000_000, 'SOFTWARE', 1280, 720)
    assert video_settings({}, False) == (3_000_000, 'SOFTWARE', 1280, 720)
    for backend in ('SOFTWARE', 'AUTO', 'HARDWARE'):
        assert video_settings(dict(video_bitrate=3_000_000, video_encoder=backend, eye_width=960), True) == (3_000_000, backend, 960, 540)


@pytest.mark.parametrize('config', [
    dict(video_bitrate=True), dict(video_bitrate=9_000_000), dict(video_bitrate=0),
    dict(video_encoder='UNKNOWN'), dict(video_encoder=1), dict(eye_width=True),
    dict(eye_width=900), dict(eye_width=2560), dict(eye_width=960.),
])
def test_bad_media_configuration_cannot_start_preview(config):
    with pytest.raises(ValueError): video_settings(config, True)
