import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_v2.actions import SelectionWitness
from teleop_v2.domain import FrameReference, PresentedFrame, SourceTime
from teleop_v2.media import Capture, CaptureRegistry, EyeGeometry

_spec = importlib.util.spec_from_file_location("measured_selection", Path(__file__).parents[1]/"tools/measured_selection.py")
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)


def fixture():
    ref = FrameReference("epoch",1,"stereo")
    eye = EyeGeometry(320,240,250.,250.,160.,120.)
    capture = Capture(ref,SourceTime("clock",100,100,1_000_000_000),"model","virtual",eye,eye,
        tuple(np.eye(4).ravel()),tuple(np.eye(4).ravel()),
        tuple((side,position,tuple(np.eye(3).ravel())) for side,position in
              (("left",(1.,.2,0.)),("right",(1.,-.2,0.)))))
    registry = CaptureRegistry();registry.begin_epoch("epoch");registry.register(capture)
    observed = SimpleNamespace(sample_ns=100,wrists={side:(np.array(position),np.eye(3))
        for side,position,_ in capture.wrists_world},
        wrist_in_base=lambda side:(np.array((.3,.4,.5)),np.eye(3)))
    runtime = SimpleNamespace(registry=registry,last_observation=observed,
        model=SimpleNamespace(identity="model"),observation_sequence=7)
    select = _module.MeasuredSelection(runtime,"stereo")
    origin,direction = _module.capture_ray(capture,"left")
    return select,runtime,PresentedFrame(ref,100,1_000_000_000),SimpleNamespace(sequence=7),SelectionWitness(1,100,origin,direction,"world")


def test_anchor_is_current_measured_base_pose_not_capture_world_pose():
    select,runtime,frame,obs,witness = fixture()
    runtime.last_observation.wrists["left"][0][0] += .002
    result = select("left",witness,frame,obs,200)
    assert result.anchor.position == (.3,.4,.5)
    assert result.observation_sequence == 7


@pytest.mark.parametrize("failure",("drift","rotation","wrong_ring","unknown_frame","revision","old_measurement"))
def test_unqualified_current_or_capture_geometry_cannot_acquire(failure):
    select,runtime,frame,obs,witness = fixture()
    now = 200
    if failure == "drift":runtime.last_observation.wrists["left"][0][0] += .0051
    if failure == "rotation":runtime.last_observation.wrists["left"] = (np.array((1.,.2,0.)),np.diag((-1.,-1.,1.)))
    if failure == "wrong_ring":witness = SelectionWitness(1,100,(0.,0.,0.),tuple(np.array((1.,-.2,0.))/np.linalg.norm((1.,-.2,0.))),"world")
    if failure == "unknown_frame":frame = PresentedFrame(FrameReference("retired",1,"stereo"),100,1_000_000_000)
    if failure == "revision":obs.sequence=6
    if failure == "old_measurement":now=250_000_101
    assert select("left",witness,frame,obs,now) is None
