"""Actual registry/revision boundary with explicitly synthetic RGB captures."""
from dataclasses import replace
import sys
import pytest
from teleop_v2.model import PROJECT
from teleop_v2.domain import SourceTime,FrameReference,PresentedFrame
from test_body_runtime import configuration,inputs,OwnerRig
from test_media import capture
sys.path.insert(0,str(PROJECT/'tools'))
from native_route import NativeRoute


def parked_registry(configuration):
    rig=OwnerRig(configuration)
    try:
        rig.enable();rig.advance();assert rig.send(rig.action('calibrate')).accepted
        route=NativeRoute.__new__(NativeRoute);route._initialize(rig.runtime);route.sync_revision()
        rig.disable();assert rig.runtime.operations.parking
        # Synthetic acquisition/presentation at the OLD still-current optical
        # epoch. No actual RGB/optical qualification is claimed by this test.
        source=SourceTime('local-monotonic',rig.now,rig.now,rig.now+1_000_000_000)
        ref=FrameReference(route.capture_epoch,rig.frames,'virtual-rgb-profile')
        rig.runtime.registry.register(replace(capture(rig.frames),reference=ref,source=source))
        rig.s.resolve_capture=rig.runtime.registry.resolve
        assert rig.s.present(PresentedFrame(ref,rig.now,rig.now+1_000_000_000),'operator',rig.s.session_epoch,rig.now)
        assert rig.runtime._park_eligible(rig.now)
        return rig,route,ref,source
    except BaseException:rig.close();raise


def test_acknowledged_disable_does_not_retire_unchanged_optical_evidence(configuration):
    rig,route,ref,source=parked_registry(configuration)
    try:
        route.sync_revision()
        assert rig.runtime.registry.resolve(ref)is source
        assert rig.runtime._park_eligible(rig.now)
        assert route.counts['authority_only_revisions']==1
        route.sync_revision()
        assert route.counts['authority_only_revisions']==1
        # No time was renewed: original500ms video expiry remains binding.
        assert rig.s._video_reason(rig.s.presentation,source.earliest_ns+500_000_000)=='video_stale'
    finally:rig.close()


@pytest.mark.parametrize('change',['scene','session','calibration','config','aborted'])
def test_only_exact_acknowledged_disable_may_retain_the_capture_epoch(configuration,change):
    rig,route,ref,source=parked_registry(configuration)
    try:
        if change=='scene':rig.s.scene_revision+=1
        elif change=='session':rig.s.session_epoch+='-new'
        elif change=='calibration':rig.s.calibration_revision+=1
        elif change=='config':rig.s.config_hash+='-new'
        else:rig.runtime.operations.abort('declared_test_abort',rig.now)
        route.sync_revision()
        assert rig.runtime.registry.resolve(ref)is None
        assert route.capture_epoch!=ref.epoch
        assert route.counts['authority_only_revisions']==0
    finally:rig.close()
