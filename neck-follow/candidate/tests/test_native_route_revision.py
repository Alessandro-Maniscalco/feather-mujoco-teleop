"""Pure revision fence tests; no native server or actuator started."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import native_route
from teleop_v2.domain import FrameReference, SourceTime
from teleop_v2.camera_mount import HEAD_MOUNT
from teleop_v2.media import CaptureRegistry
from teleop_v2.rendering import RenderReceipt,FRAME_HANDOFF_HASH
from test_media import capture


class Renderer:
    def __init__(self, *args, camera_mount):
        assert camera_mount==HEAD_MOUNT
        self.profile = SimpleNamespace(identity="profile")
        self.pending = None
        self.offered = []
    def offer(self,snapshot):self.offered.append(snapshot);return True
    def poll(self):
        raise AssertionError("owner must never read pixels")
    def export_frame_channel(self):return "owned-frame-channel"
    def status(self): return []
    def close(self): return {}


class Transport:
    def __init__(self, *args, frame_source=None, executor_period_ns, decoded_rgb=False,
                 browser_clock_epoch=None,intent_window=False,video_max_bitrate=3_000_000):
        self.events, self.frames = [], []
        self.executor_period_ns = executor_period_ns
        self.browser_clock_epoch,self.intent_window=browser_clock_epoch,intent_window
        self.video_max_bitrate=video_max_bitrate
    def poll(self,*,controls_only=False):
        rows=self.events if not controls_only else [row for row in self.events if row['kind']not in('intent','decoded')][:8]
        self.events=[row for row in self.events if row not in rows]
        return rows
    def offer_frame(self, frame): self.frames.append(frame); return True
    def close(self): return {}


def route(monkeypatch, period_ns=10_000_000, *, window=False):
    monkeypatch.setattr(native_route, "RenderWorker", Renderer)
    monkeypatch.setattr(native_route, "LoopbackTransport", Transport)
    runtime = SimpleNamespace(period_ns=period_ns, registry=CaptureRegistry(), model=SimpleNamespace(xml="unused", identity="model"),
        profile=SimpleNamespace(raw={'operator_pose_history_policy':'original_browser_intent_window_v1'} if window else {}),
        supervisor=SimpleNamespace(session_epoch="session", config_hash="config", model_hash="model",
            scene_revision=0, calibration_revision=0),external_fault=lambda *a,**k:None)
    return native_route.NativeRoute(runtime, "unused",**({'browser_clock_epoch':'browser-test'} if window else {}))


def test_control_read_does_not_schedule_capture_or_consume_an_arm_goal(monkeypatch):
    r=route(monkeypatch);r.next_capture_ns=0
    original={'kind':'action','data':b'original-wire','received_ns':1929963891033069}
    pose={'kind':'intent','data':b'not-consumed'}
    r.transport.events=[original,pose]
    assert r.poll(1929963891820615,controls_only=True)==([],[])
    assert r.take_control_events()==[original]
    assert r.transport.events==[pose]and not r.render.offered and r.next_capture_ns==0


@pytest.mark.parametrize('selected',[False,True])
def test_original_window_native_capability_follows_explicit_profile(monkeypatch,selected):
    r=route(monkeypatch,window=selected)
    assert r.transport.intent_window is selected
    assert r.transport.browser_clock_epoch==('browser-test' if selected else None)


@pytest.mark.parametrize("period_ns", [10_000_000,20_000_000])
def test_native_route_binds_transport_poll_to_actual_runtime_period(monkeypatch,period_ns):
    r=route(monkeypatch,period_ns)
    assert r.transport.executor_period_ns==period_ns


def frame(epoch, frame_id=1):
    cap = replace(capture(frame_id), reference=FrameReference(epoch, frame_id, "profile"),
                  mount_hash=HEAD_MOUNT,
                  source=SourceTime("local-monotonic", frame_id*100, frame_id*100, 10_000, frame_id*100))
    return RenderReceipt(cap,640,240,101,102,0.)


@pytest.mark.parametrize("field,value", [("calibration_revision",1), ("scene_revision",1),
                                         ("config_hash","new"), ("session_epoch","new")])
def test_revision_retires_registry_before_next_action_in_same_batch(monkeypatch, field, value):
    r = route(monkeypatch)
    old = frame(r.capture_epoch)
    r.runtime.registry.register(old.capture)
    assert r.runtime.registry.resolve(old.capture.reference)
    setattr(r.runtime.supervisor, field, value)
    r.sync_revision()  # Called before the next action, without an intervening poll.
    assert r.runtime.registry.resolve(old.capture.reference) is None
    assert r.capture_epoch != old.capture.reference.epoch
    epoch = r.capture_epoch
    assert r.sync_revision() == epoch


def test_late_retired_render_and_decode_cannot_repopulate_new_epoch(monkeypatch):
    r = route(monkeypatch)
    old = frame(r.capture_epoch)
    r.runtime.registry.register(old.capture)
    r.transport.events = [{"kind":"capture","receipt":old,"submitted_ns":105,"handoff_hash":FRAME_HANDOFF_HASH},
                          {"kind":"decoded", "reference":old.capture.reference, "capture_ns":100, "decode_ns":110}]
    r.runtime.supervisor.calibration_revision += 1
    r.sync_revision()
    r.next_capture_ns = 1000
    assert r.poll(200) == ([], [])
    assert not r.transport.frames and not len(r.runtime.registry)
    assert r.counts["retired_renders"] == r.counts["ineligible_decodes"] == 1
    new = frame(r.capture_epoch, 2)
    wrong = {"kind":"decoded", "reference":new.capture.reference, "capture_ns":201, "decode_ns":220}
    exact = dict(wrong, capture_ns=200)
    r.transport.events = [{"kind":"capture","receipt":new,"submitted_ns":205,"handoff_hash":FRAME_HANDOFF_HASH},wrong, exact]
    assert r.poll(210) == ([], [exact])
    assert not r.transport.frames


def test_registered_original_capture_receipts_are_retained_at_exact_epoch_retirement(monkeypatch):
    r=route(monkeypatch);old_epoch=r.capture_epoch
    receipts=[frame(old_epoch,i)for i in(1,2)]
    r.transport.events=[dict(kind='capture',receipt=p,submitted_ns=p.capture.source.original+5,
        handoff_hash=FRAME_HANDOFF_HASH)for p in receipts]
    r.next_capture_ns=1000;r.poll(210)
    assert len(r.runtime.registry)==2
    r.runtime.supervisor.calibration_revision+=1;r.sync_revision()
    rows=[e for e in r.rows if e['kind']=='capture_epoch_retired']
    assert len(rows)==1
    e=rows[0]
    assert e['retired_capture_epoch']==old_epoch and e['active_capture_epoch']==r.capture_epoch
    assert e['registered_originals']==((1,100,105),(2,200,205))
    assert type(e['observed_ns'])is int and e['observed_ns']>0
    assert not r._capture_receipts and not len(r.runtime.registry)
    r.sync_revision()
    assert len([e for e in r.rows if e['kind']=='capture_epoch_retired'])==1


def test_model_change_retires_capture_then_requires_new_route(monkeypatch):
    r = route(monkeypatch)
    old = frame(r.capture_epoch)
    r.runtime.registry.register(old.capture)
    r.runtime.supervisor.model_hash = "replacement-model"
    with pytest.raises(RuntimeError, match="requires_restart"):
        r.sync_revision()
    assert r.runtime.registry.resolve(old.capture.reference) is None


@pytest.mark.parametrize("mutation", ["hash", "type", "profile", "model"])
def test_direct_metadata_contract_rejects_wrong_receipt_without_admission(monkeypatch,mutation):
    r=route(monkeypatch)
    receipt=frame(r.capture_epoch)
    digest=FRAME_HANDOFF_HASH
    if mutation=="hash":digest="wrong"
    elif mutation=="type":receipt=SimpleNamespace(capture=receipt.capture)
    elif mutation=="profile":receipt=replace(receipt,capture=replace(receipt.capture,
        reference=replace(receipt.capture.reference,profile_hash="other")))
    elif mutation=="model":receipt=replace(receipt,capture=replace(receipt.capture,model_hash="other"))
    r.transport.events=[{"kind":"capture","receipt":receipt,"handoff_hash":digest,"submitted_ns":105}]
    r.next_capture_ns=1000
    assert r.poll(200)==([],[])
    assert r.health_fault is not None and len(r.runtime.registry)==0


def test_missing_capture_metadata_never_guesses_nearest_frame_and_consumer_closes_first(monkeypatch):
    r=route(monkeypatch)
    receipt=frame(r.capture_epoch)
    r.transport.events=[{"kind":"decoded","reference":receipt.capture.reference,"capture_ns":100,"decode_ns":110}]
    r.next_capture_ns=1000
    assert r.poll(200)==([],[]) and r.counts["ineligible_decodes"]==1
    order=[]
    r.transport.close=lambda:order.append("native")
    r.render.close=lambda:order.append("renderer")
    r.close()
    assert order==["native","renderer"]


def test_repeated_or_regressed_plant_observation_does_not_create_new_capture_while_control_polls_continue(monkeypatch):
    import numpy as np
    r=route(monkeypatch)
    r.runtime.last_observation=SimpleNamespace(sample_ns=100,model_identity="model",qpos=np.zeros(2),qvel=np.zeros(2),
        simulation_time_s=1.,wrists={side:(np.zeros(3),np.eye(3)) for side in ("left","right")})
    for index in range(7):
        r.transport.events=[{"kind":"ack","participant_id":"simulator","data":b"{}"}]
        assert r.poll(100+index*33_333_334)==([],[])
        assert len(r.take_control_events())==1
    assert len(r.render.offered)==1
    assert r.render.offered[0].source.original==100 and r.frame_id==1
    assert r.counts["nonadvancing_observation_skips"]==6
    # Calibration retirement cannot relabel the same observation as a fresh
    # native capture. Its original time must also advance across epochs.
    r.runtime.supervisor.calibration_revision+=1
    r.runtime.last_observation.sample_ns=99
    r.poll(250_000_000)
    assert len(r.render.offered)==1 and r.frame_id==1
    r.runtime.last_observation.sample_ns=101
    r.poll(300_000_000)
    assert len(r.render.offered)==2 and r.frame_id==2
    assert r.render.offered[1].source.original==101
    assert r.render.offered[1].reference.epoch!=r.render.offered[0].reference.epoch
