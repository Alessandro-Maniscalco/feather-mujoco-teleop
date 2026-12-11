"""Detached MuJoCo snapshot renderer. Never writes the plant's MjData.

All qpos assignments are to scratch render data in an owned spawned process.
Input/output each retain one latest item; source time is never render time.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from functools import cached_property, lru_cache
import hashlib
import json
import math
import multiprocessing as mp
import os
import sys
import queue
import time
from threading import Lock
import traceback
from typing import Any
import xml.etree.ElementTree as ET

from .domain import FrameReference, SourceTime
from .media import Capture, EyeGeometry
from .shared_slot import LatestSharedSlot, SharedFlag
from .atomic_queue import AtomicPipeQueue
from .camera_mount import WORLD_MOUNT, HEAD_MOUNT, HEAD_CALIBRATION, HEAD_MOUNTS, measured_head_camera


_RENDER_SPAWN_LOCK = Lock()
FRAME_HANDOFF_CONTRACT = {
    "version":1,"pixels":"one immutable RenderedFrame RGB24 object; sole renderer writer/native reader",
    "metadata":"RenderReceipt from the exact accepted frame object; no pixels",
    "capture":"exact FrameReference, original SourceTime, model/mount, both intrinsics/transforms, measured wrists",
    "admission":"current epoch/profile/model and exact native frame_id/original-ns metadata; unknown rejects",
}
FRAME_HANDOFF_HASH = hashlib.sha256(json.dumps(FRAME_HANDOFF_CONTRACT,sort_keys=True).encode()).hexdigest()


@dataclass(frozen=True)
class StereoProfile:
    """Finite synthetic calibration; no physical lens/mount claim.

    Render360x260, then distinct left/right320x240 crops. Intrinsics use pixel
    edge coordinates (the center of pixel index i is i+.5).
    """
    width: int = 320
    height: int = 240
    raw_width: int = 360
    raw_height: int = 260
    baseline_m: float = .064
    fovy_degrees: float = 60.
    left_crop: tuple[int, int] = (10, 10)
    right_crop: tuple[int, int] = (25, 5)
    diagnostic_scene: str | None = None

    def __post_init__(self) -> None:
        if (any(type(v) is not int for v in (self.width, self.height, self.raw_width, self.raw_height))
                or min(self.width, self.height, self.raw_width, self.raw_height) <= 0 or max(self.raw_width, self.raw_height) > 2048):
            raise ValueError("invalid finite render raster")
        if not 0 < self.baseline_m <= .2 or not 10 <= self.fovy_degrees <= 120:
            raise ValueError("invalid synthetic camera calibration")
        for x, y in (self.left_crop, self.right_crop):
            if type(x) is not int or type(y) is not int or min(x, y) < 0 or x+self.width > self.raw_width or y+self.height > self.raw_height:
                raise ValueError("crop outside source raster")
        if self.diagnostic_scene is not None:
            from .image_detail import SCENE_ID
            if self.diagnostic_scene!=SCENE_ID:raise ValueError("explicit_diagnostic_scene_identity")
        # Freeze caller-provided sequences before retaining a profile hash.
        object.__setattr__(self,"left_crop",tuple(self.left_crop))
        object.__setattr__(self,"right_crop",tuple(self.right_crop))

    @cached_property
    def identity(self) -> str:
        value=asdict(self)
        if self.diagnostic_scene is None:value.pop("diagnostic_scene")
        return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()

    def eye(self, side: str) -> EyeGeometry:
        if side not in ("left", "right"):
            raise ValueError("unknown eye")
        fy = self.raw_height/(2*math.tan(math.radians(self.fovy_degrees)/2))
        raw = EyeGeometry(self.raw_width, self.raw_height, fy, fy, self.raw_width/2, self.raw_height/2)
        x, y = self.left_crop if side == "left" else self.right_crop
        return raw.crop_resize(x, y, self.width, self.height, self.width, self.height)


def stereo_for_profile(profile):
    from .camera_mount import mount_for_profile,ZED_X_NOMINAL_MOUNT
    diagnostic=None
    if 'operator_image_detail'in profile.raw:
        from .image_detail import selected_plan,SCENE_ID
        diagnostic=selected_plan(profile.raw)
    media=profile.raw.get('operator_media_quality','diagnostic_320_v1')
    rasters={'diagnostic_320_v1':(320,200),'detail_480_v1':(480,300),
             'detail_640_v1':(640,400),'detail_960_v1':(960,600)}
    if media not in rasters:raise ValueError('explicit_bounded_media_quality_required')
    if mount_for_profile(profile)==ZED_X_NOMINAL_MOUNT:
        # Same rays/aspect as the old nominal 1920x1200, fx=fy=737
        # reference, downsampled 6x. Preserve rays while staying inside the
        # existing bounded native/browser stereo-raster budget.
        width,height=rasters[media]
        return StereoProfile(width=width,height=height,raw_width=width,raw_height=height,
            baseline_m=.12,fovy_degrees=math.degrees(2*math.atan(600/737)),left_crop=(0,0),right_crop=(0,0),diagnostic_scene=SCENE_ID if diagnostic else None)
    if media!='diagnostic_320_v1':raise ValueError('detail_media_requires_explicit_nominal_mount')
    return StereoProfile()


def video_bitrate_for_profile(profile):
    policy=profile.raw.get('operator_media_quality','diagnostic_320_v1')
    try:return {'diagnostic_320_v1':3_000_000,'detail_480_v1':8_000_000,
                'detail_640_v1':8_000_000,'detail_960_v1':12_000_000}[policy]
    except (KeyError,TypeError):raise ValueError('explicit_bounded_media_quality_required')from None


def look_at_optical(position=(1.6, 0., 1.), target=(.25, 0., .65)) -> tuple[float, ...]:
    import numpy as np
    p, target = np.asarray(position, float), np.asarray(target, float)
    forward = target-p
    if not np.isfinite(p).all() or not np.isfinite(target).all() or np.linalg.norm(forward) < 1e-9:
        raise ValueError("invalid camera look-at")
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0., 0., 1.])
    if np.linalg.norm(right) < 1e-9:
        raise ValueError("camera optical pole undefined")
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    result = np.eye(4)
    result[:3, :3] = np.column_stack((right, down, forward))
    result[:3, 3] = p
    return tuple(result.flat)


@lru_cache(maxsize=1)
def _default_camera_world():
    """Only the fixed synthetic mount is cached, never measured geometry."""
    return look_at_optical()


def _scalar_tuple(values):
    # Actual plant arrays are float64. ndarray.tolist copies their exact binary
    # values into native floats, avoiding a pickle wrapper for every scalar.
    return tuple(values.tolist()) if hasattr(values,"tolist") else tuple(map(float,values))


@dataclass(frozen=True)
class SceneSnapshot:
    reference: FrameReference
    source: SourceTime
    model_hash: str
    qpos: tuple[float, ...]
    qvel: tuple[float, ...]
    simulation_time_s: float
    camera_center_world: tuple[float, ...] | None
    wrists_world: tuple[tuple[str, tuple[float, ...], tuple[float, ...]], ...]
    camera_mount: str = WORLD_MOUNT
    diagnostic_motor_off: object = None

    @classmethod
    def from_observation(cls, observation: Any, reference: FrameReference, camera_center_world=None,
                         *, plant_clock_epoch="plant", proof_lifetime_ns=5_000_000_000,camera_mount=WORLD_MOUNT):
        if observation.sample_ns < 0 or proof_lifetime_ns <= 0:
            raise ValueError("invalid snapshot source time")
        if camera_mount!=WORLD_MOUNT and camera_mount not in HEAD_MOUNTS or camera_mount in HEAD_MOUNTS and camera_center_world is not None:
            raise ValueError('explicit measured head mount or world camera required')
        return cls(reference, SourceTime(plant_clock_epoch, observation.sample_ns, observation.sample_ns,
                                        observation.sample_ns+proof_lifetime_ns, observation.sample_ns),
                   observation.model_identity, _scalar_tuple(observation.qpos), _scalar_tuple(observation.qvel),
                   observation.simulation_time_s,
                   None if camera_mount in HEAD_MOUNTS else (_default_camera_world() if camera_center_world is None else tuple(camera_center_world)),
                   tuple((side, _scalar_tuple(observation.wrists[side][0]), _scalar_tuple(observation.wrists[side][1].ravel()))
                         for side in ("left", "right")),camera_mount)


@dataclass(frozen=True)
class RenderedFrame:
    capture: Capture
    pixels: bytes
    width: int
    height: int
    render_started_ns: int
    render_finished_ns: int
    wrist_snapshot_max_error_m: float

    diagnostic_motor_off: object = None

    def receipt(self):
        return RenderReceipt(self.capture,self.width,self.height,self.render_started_ns,
                             self.render_finished_ns,self.wrist_snapshot_max_error_m,self.diagnostic_motor_off)


@dataclass(frozen=True)
class RenderReceipt:
    """Exact metadata of one immutable frame accepted by the native child."""
    capture: Capture
    width: int
    height: int
    render_started_ns: int
    render_finished_ns: int
    wrist_snapshot_max_error_m: float
    diagnostic_motor_off: object = None


def _offer_latest(target: Any, value: Any) -> bool:
    try:
        target.put_nowait(value)
        return True
    except queue.Full:
        if isinstance(target, LatestSharedSlot):
            return False  # Oversize is a drop; a producer must never read SPSC.
        try:
            target.get_nowait()
        except queue.Empty:
            return False  # A feeder owns the only slot; drop this new offer.
        try:
            target.put_nowait(value)
            return True
        except queue.Full:
            return False


def _render_loop(xml: str, model_hash: str, profile: StereoProfile, incoming, outgoing, status, stop,
                 stall_event, oracle_points,camera_mount):
    os.environ["MUJOCO_GL"] = "cgl" if sys.platform == "darwin" else "egl"
    # A large unconsumed final frame must not make process exit wait forever
    # for multiprocessing's pipe feeder. Pending frames have no shutdown value.
    outgoing.cancel_join_thread()
    try:
        import mujoco
        import numpy as np
        tree = ET.fromstring(xml)
        visual = tree.find("visual")
        if visual is None:
            visual = ET.SubElement(tree, "visual")
        global_visual = visual.find("global")
        if global_visual is None:
            global_visual = ET.SubElement(visual, "global")
        global_visual.set("offwidth", str(profile.raw_width))
        global_visual.set("offheight", str(profile.raw_height))
        body = tree.find("worldbody")
        for side in ("left", "right"):
            ET.SubElement(body, "camera", name="v2_"+side, pos="0 0 0", fovy=str(profile.fovy_degrees))
        from .model_compilation import compile_model, release_startup_heap
        model = compile_model(ET.tostring(tree, encoding="unicode"))
        scratch = mujoco.MjData(model)
        renderer = mujoco.Renderer(model, height=profile.raw_height, width=profile.raw_width)
        camera_ids = {s: model.camera("v2_"+s).id for s in ("left", "right")}
        base_id = model.body('base_link').id
        head_id=model.body(HEAD_MOUNTS[camera_mount]['body']).id if camera_mount in HEAD_MOUNTS else None
        release_startup_heap()
        _offer_latest(status, ("ready", os.getpid()))
        try:
            while not stop.is_set():
                try:
                    snapshot = incoming.get(timeout=.1)
                except queue.Empty:
                    continue
                while stall_event.is_set() and not stop.is_set():
                    time.sleep(.002)
                if stop.is_set():
                    break
                started = time.monotonic_ns()
                if snapshot.model_hash != model_hash or snapshot.reference.profile_hash != profile.identity:
                    _offer_latest(status, ("rejected", "snapshot model/profile mismatch"))
                    continue
                if snapshot.camera_mount!=camera_mount or camera_mount in HEAD_MOUNTS and snapshot.camera_center_world is not None:
                    raise ValueError('snapshot camera mount mismatch')
                if len(snapshot.qpos) != model.nq or len(snapshot.qvel) != model.nv:
                    raise ValueError("snapshot model dimensions")
                scratch.qpos[:] = snapshot.qpos  # Detached scratch, never actuation.
                scratch.qvel[:] = snapshot.qvel
                scratch.time = snapshot.simulation_time_s
                if not np.isfinite(scratch.qpos).all() or not np.isfinite(scratch.qvel).all():
                    raise ValueError("nonfinite snapshot")
                if camera_mount in HEAD_MOUNTS:
                    # Kinematics uses this exact measured snapshot in detached
                    # render data. No commanded camera/body pose is consulted.
                    mujoco.mj_kinematics(model,scratch)
                    center=measured_head_camera(scratch.xpos[head_id],scratch.xmat[head_id].reshape(3,3),camera_mount)
                else:
                    center = np.asarray(snapshot.camera_center_world, float).reshape(4, 4)
                if (not np.isfinite(center).all() or not np.allclose(center[3], [0, 0, 0, 1])
                        or not np.allclose(center[:3, :3].T @ center[:3, :3], np.eye(3), atol=1e-8)
                        or abs(np.linalg.det(center[:3, :3])-1) > 1e-8):
                    raise ValueError("invalid optical camera pose")
                eye_world = {}
                for side, sign in (("left", -1), ("right", 1)):
                    optical = center.copy()
                    optical[:3, 3] += sign*profile.baseline_m/2*center[:3, 0]
                    eye_world[side] = tuple(optical.flat)
                    render_rotation = optical[:3, :3] @ np.diag([1., -1., -1.])
                    camera = camera_ids[side]
                    model.cam_pos[camera] = optical[:3, 3]
                    mujoco.mju_mat2Quat(model.cam_quat[camera], render_rotation.reshape(9))
                mujoco.mj_forward(model, scratch)
                errors = []
                for side, captured_position, captured_rotation in snapshot.wrists_world:
                    site = model.site("hand_"+side+"_tcp").id
                    errors.append(float(np.max(np.abs(scratch.site_xpos[site]-captured_position))))
                    if not np.allclose(scratch.site_xmat[site], captured_rotation, atol=1e-10, rtol=0):
                        raise ValueError("capture wrist orientation mismatch")
                if len(errors) != 2 or max(errors) > 1e-10:
                    raise ValueError("capture wrist position mismatch")
                if profile.diagnostic_scene is not None:
                    from .image_detail import MotorOffWitness,chart_rgb
                    if(type(snapshot.diagnostic_motor_off)is not MotorOffWitness or snapshot.diagnostic_motor_off.original_ns!=snapshot.source.original):
                        raise ValueError("diagnostic_scene_requires_original_motor_off")
                images = []
                for side, crop in (("left", profile.left_crop), ("right", profile.right_crop)):
                    renderer.update_scene(scratch, camera="v2_"+side)
                    # Qualification-only world fiducials. They are declared
                    # graphics, never measured robot surface/physical markers.
                    for position, color in oracle_points:
                        index = renderer.scene.ngeom
                        mujoco.mjv_initGeom(renderer.scene.geoms[index], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.array([.02, .02, .02]), np.asarray(position), np.eye(3).reshape(9), np.asarray(color))
                        renderer.scene.geoms[index].emission = 1.
                        renderer.scene.ngeom += 1
                    raw = renderer.render()
                    x, y = crop
                    images.append(raw[y:y+profile.height, x:x+profile.width].copy())
                capture = Capture(snapshot.reference, snapshot.source, model_hash,
                                  camera_mount, profile.eye("left"), profile.eye("right"),
                                  eye_world["left"], eye_world["right"], snapshot.wrists_world,
                                  tuple(float(x) for row in range(3) for x in
                                      (*scratch.xmat[base_id].reshape(3,3)[row],scratch.xpos[base_id,row]))+(0.,0.,0.,1.))
                pixels = chart_rgb()if profile.diagnostic_scene is not None else np.concatenate(images, axis=1).tobytes()
                _offer_latest(outgoing, RenderedFrame(capture, pixels, profile.width*2, profile.height,
                                                      started, time.monotonic_ns(), max(errors),snapshot.diagnostic_motor_off))
        finally:
            renderer.close()
            _offer_latest(status, ("closed", os.getpid()))
    except BaseException as exc:
        _offer_latest(status, ("error", type(exc).__name__, str(exc)[:256], traceback.format_exc()[-2000:]))
        raise


class RenderWorker:
    def __init__(self, xml: str, model_hash: str, profile: StereoProfile | None = None, *, oracle_points=(),camera_mount=WORLD_MOUNT):
        from .lifetime import ensure_owned_scope, register_owned_child
        ensure_owned_scope()
        if camera_mount!=WORLD_MOUNT and camera_mount not in HEAD_MOUNTS:raise ValueError('declared camera mount required')
        self.camera_mount=camera_mount
        self.profile = profile or StereoProfile()
        self.model_hash = model_hash
        context = mp.get_context("spawn")
        self._input = LatestSharedSlot(65_536)
        self._output = LatestSharedSlot(self.profile.width*2*self.profile.height*3+65_536)
        self._status = AtomicPipeQueue(maxsize=16)
        self._stop, self.stall_event = SharedFlag(), SharedFlag()
        self.process = context.Process(target=_render_loop,
            args=(xml, model_hash, self.profile, self._input, self._output, self._status,
                  self._stop, self.stall_event, oracle_points,camera_mount), daemon=True)
        # Spawn reimports __main__ before entering _render_loop. That module
        # may already import MuJoCo, which selects its GL backend at import.
        # Set the owned child's inherited backend before exec, then restore
        # the parent immediately. Serialize our launches to make restoration
        # well-defined when multiple renderer owners start concurrently.
        with _RENDER_SPAWN_LOCK:
            prior_backend = os.environ.get("MUJOCO_GL")
            os.environ["MUJOCO_GL"] = "cgl" if sys.platform == "darwin" else "egl"
            try:
                self.process.start()
            finally:
                if prior_backend is None:
                    os.environ.pop("MUJOCO_GL", None)
                else:
                    os.environ["MUJOCO_GL"] = prior_backend
        register_owned_child(self.process,"renderer")
        self.offered = self.dropped = 0
        self.closed = False
        self._output_exported = False

    def status(self) -> list:
        rows = []
        for _ in range(16):
            try:
                rows.append(self._status.get_nowait())
            except queue.Empty:
                return rows
        return rows

    def offer(self, snapshot: SceneSnapshot) -> bool:
        if self.closed or snapshot.model_hash != self.model_hash or snapshot.reference.profile_hash != self.profile.identity:
            raise ValueError("closed worker or mismatched snapshot")
        if snapshot.camera_mount!=self.camera_mount or self.camera_mount in HEAD_MOUNTS and snapshot.camera_center_world is not None:
            raise ValueError('snapshot camera mount mismatch')
        self.offered += 1
        accepted = _offer_latest(self._input, snapshot)
        self.dropped += not accepted
        return accepted

    def poll(self) -> RenderedFrame | None:
        if self._output_exported:
            raise RuntimeError("native child owns sole frame reader")
        try:
            return self._output.get_nowait()
        except queue.Empty:
            return None

    def export_frame_channel(self):
        if self.closed or self._output_exported:
            raise RuntimeError("frame reader already assigned or closed")
        self._output_exported = True
        return self._output

    def close(self, timeout_s=2.) -> dict:
        if self.closed:
            return {"already_closed": True, "exit_code": self.process.exitcode}
        self.closed = True
        self._stop.set()
        self.process.join(timeout_s)
        forced = self.process.is_alive()
        if forced:
            self.process.terminate()
            self.process.join(1)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(1)
        receipt = {"pid": self.process.pid, "forced": forced, "exit_code": self.process.exitcode,
                   "camera_mount":self.camera_mount,
                   "alive": self.process.is_alive(), "status": self.status(),
                   "input_overwrites": self._input.overwrites, "output_overwrites": self._output.overwrites}
        receipt["output_consumer"] = "native" if self._output_exported else "parent"
        for channel in (self._input, self._output, self._status):
            channel.cancel_join_thread()
            channel.close()
        return receipt
