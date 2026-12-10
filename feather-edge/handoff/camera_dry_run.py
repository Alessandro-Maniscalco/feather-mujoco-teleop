"""Dependency-free synthetic camera receipt rehearsal, no camera/SDK imports."""
from dataclasses import asdict, replace
import json, sys
from pathlib import Path
base = Path(__file__).resolve().parents[1]
for candidate in (base/'ajux/src', base/'src'):
    if candidate.exists(): sys.path.insert(0, str(candidate))
from feather_teleop_ajux.camera_contract import (
    CameraFrame, CameraProfile, CameraGate, ClockMap, PoseObservation, TimeInterval)


def fixture():
    profile = CameraProfile('synthetic_fixture', 'fake-session', '0'*64, 2, 1, 'mono', .5, .05, 'fake-robot')
    clock = ClockMap('fake-image-seconds', 'fake-epoch', 90., .001, TimeInterval(100., 101.))
    frame = CameraFrame('fake-session', 1, '0'*64, 2, 1, 'mono', 'rectified_pinhole',
                        'RGB8', 6, b'\xff\0\0\0\0\xff', 'fake-image-seconds', 'fake-epoch',
                        10.02, 'scene_snapshot', TimeInterval(0., 0.))
    before = PoseObservation(TimeInterval(100.01, 100.011), (0,0,0), (0,0,0,1), 'fake-robot', 'measured_fk')
    after = PoseObservation(TimeInterval(100.03, 100.031), (0,0,0), (0,0,0,1), 'fake-robot', 'measured_fk')
    return profile, clock, frame, before, after


def run():
    profile, clock, frame, before, after = fixture()
    gate = CameraGate(profile)
    receipt = gate.observe(frame, clock, before, after, 100.04)
    checks = [dict(name='Atomic synthetic receipt admitted without physical qualification',
                   passed=not receipt['physical_calibration_verified'] and not receipt['execution_authorized'])]
    faults = [
        ('New frame ID cannot refresh cached image', replace(frame, frame_id=2)),
        ('Raw pixels cannot use rectified geometry', replace(frame, frame_id=2, projection='raw_distorted')),
        ('Publication time cannot masquerade as capture', replace(frame, frame_id=2, timestamp_meaning='publication')),
        ('Stream restart requires a new gate/profile', replace(frame, frame_id=2, generation='other-session'))]
    for name, fault in faults:
        try: gate.observe(fault, clock, before, after, 100.04)
        except ValueError: checks.append(dict(name=name, passed=True))
        else: raise AssertionError(name)
    return dict(scope='Synthetic receipt contract only, no hardware/simulator/network',
                checks=checks, receipt={k: asdict(v) if hasattr(v, '__dataclass_fields__') else
                    [asdict(p) for p in v] if k=='pose_bracket' else v for k,v in receipt.items()})


if __name__ == '__main__': print(json.dumps(run(), indent=2))
