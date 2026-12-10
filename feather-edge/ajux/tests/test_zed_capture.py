import pytest
from feather_teleop_ajux.zed_capture import CameraSample, ZedCapture, map_sdk_timestamp, pack_stereo_pixels, scaled_camera_information
from feather_teleop_ajux.camera_metadata import pack_camera, unpack_camera


def test_source_age_survives_clock_mapping():
    stamp, uncertainty = map_sdk_timestamp(1_000_000_000, 1_080_000_000, 20., 20.002)
    assert stamp == pytest.approx(19.921)
    assert uncertainty == pytest.approx(.001)
    assert 20.002-stamp > .08


@pytest.mark.parametrize('values', [
    (0, 1, 20., 20.001), (20, 19, 20., 20.001),
    (1, 600_000_001, 20., 20.001), (1, 2, 20., 20.03),
    (1, 2, 20., 19.), (True, 2, 20., 20.001),
])
def test_clock_faults_are_not_relabelled_fresh(values):
    with pytest.raises(ValueError):
        map_sdk_timestamp(*values)


def test_real_camera_metadata_is_unregistered_and_invisible():
    sample = CameraSample(2, 123, 5., .001, 5.02, 1280, 720, (530., 531., 626., 346.), b'')
    frame = sample.wire_metadata()
    assert frame['source_kind'] == 'physical_preview'
    assert frame['physical_extrinsics_qualified'] is False
    wire = unpack_camera(pack_camera(frame), 2)
    assert wire['capture_time_s'] == 5.
    assert not wire['left']['visible'] and not wire['right']['visible']
    assert wire['intrinsics'] == frame['intrinsics']


def test_constructor_has_no_device_io(tmp_path):
    capture = ZedCapture(serial=123, settings_path=tmp_path, lock_path=tmp_path/'lock')
    assert capture.thread is None and capture.latest() is None
    assert not (tmp_path/'lock').exists()


def test_stereo_pair_preserves_eye_order_pixels_and_source_identity():
    import numpy as np
    left = np.zeros((2, 3, 4), dtype=np.uint8)
    right = np.full((2, 3, 4), 199, dtype=np.uint8)
    pixels = np.frombuffer(pack_stereo_pixels(left, right), dtype=np.uint8).reshape(2, 6, 4)
    assert np.array_equal(pixels[:, :3], left)
    assert np.array_equal(pixels[:, 3:], right)
    sample = CameraSample(11, 123, 5., .001, 5.02, 1280, 720,
                          (525., 526., 630., 345.), b'', (527., 528., 641., 352.), .1204)
    assert sample.raster_width == 2560
    wire = pack_camera(sample.wire_metadata())
    assert len(wire) == 64
    restored = unpack_camera(wire, 11)
    assert restored['width'] == 1280 and restored['stereo_layout'] == 'side_by_side'
    assert restored['stereo_baseline_m'] == pytest.approx(.1204)
    assert restored['right_intrinsics'] == dict(fx=527., fy=528., cx=641., cy=352.)
    assert restored['capture_time_s'] == 5.
    assert not restored['physical_extrinsics_qualified'] and not restored['left']['visible']


@pytest.mark.parametrize('fault', ['id', 'baseline', 'right_focal', 'registration', 'layout', 'flags', 'length'])
def test_stereo_contract_rejects_unpaired_or_invalid_geometry(fault):
    sample = CameraSample(11, 123, 5., .001, 5.02, 1280, 720,
                          (525., 526., 630., 345.), b'', (527., 528., 641., 352.), .1204)
    frame = sample.wire_metadata()
    if fault == 'baseline': frame['stereo_baseline_m'] = 120.4
    if fault == 'right_focal': frame['right_intrinsics']['fx'] = 0.
    if fault == 'registration': frame['physical_extrinsics_qualified'] = True
    if fault in ('baseline', 'right_focal', 'registration'):
        with pytest.raises(ValueError): pack_camera(frame)
        return
    wire = bytearray(pack_camera(frame))
    identity = 12 if fault == 'id' else 11
    if fault == 'layout': wire[20] = 2
    if fault == 'flags': wire[21] = 0
    if fault == 'length': wire.pop()
    with pytest.raises(ValueError): unpack_camera(wire, identity)


def test_mismatched_eye_rasters_fail_instead_of_pairing_other_samples():
    import numpy as np
    with pytest.raises(ValueError):
        pack_stereo_pixels(np.zeros((2, 3, 4), dtype=np.uint8), np.zeros((2, 4, 4), dtype=np.uint8))
    with pytest.raises(ValueError):
        pack_stereo_pixels(np.zeros((2, 3, 4), dtype=np.uint8), np.zeros((2, 3, 4), dtype=np.float32))


@pytest.mark.parametrize('fault', [None, 'unscaled', 'cropped'])
def test_sdk_resolution_calibration_is_queried_and_cannot_crop(fault):
    from types import SimpleNamespace as N
    calls = []
    def information(scale):
        left=N(fx=525.*scale, fy=526.*scale, cx=631.*scale, cy=345.*scale)
        right=N(fx=527.*scale, fy=528.*scale, cx=640.*scale, cy=353.*scale)
        if fault == 'cropped' and scale != 1: left.cx -= 80
        return N(camera_model='ZED 2i',camera_configuration=N(
            resolution=N(width=1280,height=720),calibration_parameters=N(left_cam=left,right_cam=right)))
    class Camera:
        def get_camera_information(self,resolution=None):
            calls.append(resolution)
            return information(1. if resolution is None or fault == 'unscaled' else .75)
    sl=N(Resolution=lambda w,h:N(width=w,height=h))
    if fault:
        with pytest.raises(RuntimeError): scaled_camera_information(Camera(),sl,960)
    else:
        calibration,resolution=scaled_camera_information(Camera(),sl,960)
        assert resolution.width==960 and resolution.height==540
        assert len(calls)==2 and calls[1] is resolution
        lens=calibration.camera_configuration.calibration_parameters.left_cam
        assert lens.fx/960 == pytest.approx(525./1280)
        assert lens.cy/540 == pytest.approx(345./720)
        calls.clear()
        _,resolution=scaled_camera_information(Camera(),sl,1280)
        assert calls==[None] and resolution is None
