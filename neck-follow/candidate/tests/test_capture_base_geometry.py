"""Desired markers require exact measured capture frame geometry, not a world/base guess."""
from dataclasses import replace
import json,struct
import pytest
from teleop_v2.decoded_rgb import DecodedRgb
from test_decoded_rgb import frame

BASE=(0.,-1.,0.,.12,1.,0.,0.,-.09,0.,0.,1.,.23,0.,0.,0.,1.)

def test_rgb_wire_retains_exact_measured_base_pose_and_original_remote_time():
    f=frame(source=2**60+17)
    f=replace(f,capture=replace(f.capture,base_world=BASE))
    packet=f.packet();size=struct.unpack('>4sI',packet[:8])[1];header=json.loads(packet[8:8+size])
    assert header['frame']['capture']['base_world']==list(BASE)
    assert header['frame']['capture']['source']=={'clock_epoch':'remote-robot','original_ns':str(2**60+17)}
    assert header['frame']['capture']['wrists_world']==[]
    assert f.capture.base_world is BASE

@pytest.mark.parametrize('value',(list(BASE),BASE[:-1],BASE[:12]+(0.,0.,0.,2.),
    (2.,)+BASE[1:],(float('nan'),)+BASE[1:],(0.,1.)+BASE[2:]))
def test_bad_or_mutable_capture_base_pose_is_never_retained(value):
    with pytest.raises(ValueError):replace(frame().capture,base_world=value)

def test_legacy_capture_can_remain_without_a_base_transform():
    f=frame();assert f.capture.base_world is None
    assert f.metadata()['capture']['base_world'] is None
    # The operator must hide the desired marker. Measured wrists never fall
    # back to a desired position when this optional frame basis is unavailable.
    assert f.capture.wrists_world==()

def test_corrupted_owned_ipc_base_pose_is_revalidated_before_decode_delivery():
    f=frame();object.__setattr__(f.capture,'base_world',list(BASE))
    with pytest.raises(ValueError):DecodedRgb(f.capture,f.pixels,f.width,f.height,f.decode_ns)
