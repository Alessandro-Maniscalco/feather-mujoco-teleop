#!/usr/bin/env python3
"""Owned MuJoCo snapshot -> EGL stereo -> H264 -> native decode probe."""
from __future__ import annotations

import argparse
import asyncio
from dataclasses import asdict
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import secrets
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from qualify_transport import _free_ports

ORACLE_POINTS = (((.8, -.2, .9), (1., 0., 1., 1.)), ((.8, .2, .9), (0., 1., 1., 1.)))


def projection_oracle(frame):
    import numpy as np
    pixels = np.frombuffer(frame.pixels, np.uint8).reshape(frame.height, frame.width, 3).astype(float)
    rows = []
    for side, offset in (("left", 0), ("right", frame.width//2)):
        geometry = getattr(frame.capture, side)
        camera = np.array(getattr(frame.capture, side+"_world")).reshape(4, 4)
        eye = pixels[:, offset:offset+geometry.width]
        for index, (point, _) in enumerate(ORACLE_POINTS):
            # Independent homogeneous world->camera transform and pinhole math.
            optical = np.linalg.inv(camera) @ np.r_[point, 1.]
            expected = np.array([geometry.fx*optical[0]/optical[2]+geometry.cx,
                                 geometry.fy*optical[1]/optical[2]+geometry.cy])
            weight = np.minimum(eye[:, :, index], eye[:, :, 2])-eye[:, :, 1-index]
            weight = np.where(weight > 80, weight, 0.)
            yy, xx = np.indices(weight.shape)
            if weight.sum() == 0:
                raise AssertionError("fiducial absent from render")
            measured = np.array([((xx+.5)*weight).sum(), ((yy+.5)*weight).sum()])/weight.sum()
            rows.append({"side": side, "marker": index, "expected": expected.tolist(),
                         "measured": measured.tolist(), "error_px": float(np.linalg.norm(measured-expected))})
    return rows


async def child(config_path, output: Path, profile_path):
    probe_started_ns = time.monotonic_ns()
    import numpy as np
    from PIL import Image
    from livekit import api, rtc
    from livekit.rtc._proto.video_frame_pb2 import FrameMetadata
    from teleop_v2.domain import FrameReference
    from teleop_v2.model import RobotModel, SimulationProfile
    from teleop_v2.plant import MujocoPlant
    from teleop_v2.rendering import RenderWorker, SceneSnapshot, StereoProfile, look_at_optical
    from teleop_v2.media import CaptureRegistry, DecodedCaptureGate, LatestOptionalSender
    from teleop_v2.transport import LiveKitOwner, NativeProcessOwner

    cfg = json.loads(Path(config_path).read_text())
    native = NativeProcessOwner()
    model = RobotModel(profile=SimulationProfile.load(profile_path))
    plant = MujocoPlant(model)
    profile = StereoProfile()
    renderer = RenderWorker(model.xml, model.identity, profile, oracle_points=ORACLE_POINTS)
    pub, sub = rtc.Room(), rtc.Room()
    owners = [LiveKitOwner(pub), LiveKitOwner(sub)]
    registry = CaptureRegistry(120)
    registry.begin_epoch(cfg["room"])
    gate = DecodedCaptureGate(registry, cfg["room"], profile.identity)
    decoded, errors, oracle, frames, receipts = [], [], [], [], {}
    raw_rejections = []
    expected = {}
    subscribed = asyncio.Event()
    metadata_entered = asyncio.Event()
    metadata_blocker = asyncio.Event()
    async def blocked_metadata(value):
        metadata_entered.set()
        await metadata_blocker.wait()
    optional = LatestOptionalSender(blocked_metadata, timeout_s=20)

    def token(identity):
        return api.AccessToken(cfg["key"], cfg["secret"]).with_identity(identity).with_grants(
            api.VideoGrants(room_join=True, room=cfg["room"], can_publish=True, can_subscribe=True)).to_jwt()

    @sub.on("track_subscribed")
    def on_track(track, publication, participant):
        owners[1].retain(track, publication, participant)
        stream = rtc.VideoStream(track, capacity=1, format=rtc.VideoBufferType.RGBA)
        owners[1].streams.append(stream)
        async def consume():
            async for event in stream:
                metadata = event.metadata
                eligible = None if metadata is None else gate.resolve(metadata.frame_id, metadata.user_data)
                if eligible is None:
                    raw_rejections.append({"reason": "unknown decoded frame", "timestamp_us": event.timestamp_us,
                                   "metadata": None if metadata is None else {"frame_id": metadata.frame_id,
                                   "user_timestamp": metadata.user_timestamp, "user_data_hex": metadata.user_data.hex()}})
                    continue
                capture = eligible
                if metadata.user_data != struct.pack(">Q", capture.source.original_ns):
                    errors.append("original nanosecond source time changed")
                if registry.capture(capture.reference) != capture:
                    errors.append("exact registry capture missing")
                decoded.append({"frame_id": metadata.frame_id, "capture_ns": capture.source.original_ns,
                                "decode_ns": time.monotonic_ns(), "width": event.frame.width,
                                "height": event.frame.height})
                if len(decoded) == 1:
                    rgba = np.frombuffer(event.frame.data, np.uint8).reshape(event.frame.height, event.frame.width, 4)
                    Image.fromarray(rgba).save(output/"decoded-first.png")
        task = asyncio.create_task(consume())
        owners[1].tasks.append(task)
        subscribed.set()

    async def render(snapshot):
        renderer.offer(snapshot)
        deadline = time.monotonic()+20
        while time.monotonic() < deadline:
            frame = renderer.poll()
            if frame:
                return frame
            if not renderer.process.is_alive():
                raise RuntimeError(str(renderer.status()))
            await asyncio.sleep(.003)
        raise TimeoutError("detached render deadline "+str(renderer.status()))

    try:
        hold = plant.observe().arm_position
        first_observation = plant.step(hold)
        first_snapshot = SceneSnapshot.from_observation(first_observation,
            FrameReference(cfg["room"], 1, profile.identity), look_at_optical((1.6, 0, 1.), (.25, 0, .65)))
        first_frame = await render(first_snapshot)
        await pub.connect(cfg["url"], token("simulator"))
        await sub.connect(cfg["url"], token("decode-probe"))
        source = rtc.VideoSource(profile.width*2, profile.height)
        owners[0].sources.append(source)
        track = rtc.LocalVideoTrack.create_video_track("mujoco-stereo", source)
        owners[0].retain(track)
        options = rtc.TrackPublishOptions(source=rtc.TrackSource.SOURCE_CAMERA, simulcast=False,
                    video_codec=rtc.VideoCodec.H264,
                    video_encoding=rtc.VideoEncoding(max_framerate=30, max_bitrate=3_000_000))
        options.frame_metadata_features.extend([0, 1, 2])
        owners[0].retain(await pub.local_participant.publish_track(track, options))
        await asyncio.wait_for(subscribed.wait(), 5)
        optional.start()
        optional.offer(0)
        await asyncio.wait_for(metadata_entered.wait(), 1)
        began = time.monotonic_ns()
        for frame_id in range(1, 61):
            iteration_deadline = time.monotonic()+1/30
            if frame_id == 1:
                frame = first_frame
            else:
                observation = plant.step(hold)
                angle = (frame_id-1)/59
                camera = look_at_optical((1.6, .08*angle, 1.+.04*angle), (.25, 0, .65))
                snapshot = SceneSnapshot.from_observation(observation,
                    FrameReference(cfg["room"], frame_id, profile.identity), camera)
                frame = await render(snapshot)
            registry.register(frame.capture)
            expected[frame_id] = frame.capture
            oracle.extend([{"frame_id": frame_id, **row} for row in projection_oracle(frame)])
            if frame_id in (1, 60):
                Image.fromarray(np.frombuffer(frame.pixels, np.uint8).reshape(frame.height, frame.width, 3)).save(output/f"render-{frame_id}.png")
            frames.append({"frame_id": frame_id, "capture_ns": frame.capture.source.original_ns,
                           "render_started_ns": frame.render_started_ns, "render_finished_ns": frame.render_finished_ns,
                           "capture": asdict(frame.capture), "wrist_snapshot_error_m": frame.wrist_snapshot_max_error_m})
            source.capture_frame(rtc.VideoFrame(frame.width, frame.height, rtc.VideoBufferType.RGB24, frame.pixels),
                timestamp_us=(time.monotonic_ns()-began)//1000,
                metadata=FrameMetadata(frame_id=frame_id, user_timestamp=frame.capture.source.original_ns//1000,
                                       user_data=struct.pack(">Q", frame.capture.source.original_ns)))
            optional.offer(frame_id)
            await asyncio.sleep(max(0, iteration_deadline-time.monotonic()))

        # A deliberate renderer stall advances actual MuJoCo integration and
        # immutable snapshot offers. The actuator owner never waits on render.
        renderer.stall_event.set()
        start_revision = plant.revision
        start_stall = time.monotonic_ns()
        for index in range(50):
            observation = plant.step(hold)
            renderer.offer(SceneSnapshot.from_observation(observation,
                FrameReference(cfg["room"], 61+index, profile.identity)))
        stall_elapsed = time.monotonic_ns()-start_stall
        stalled_progress = plant.revision-start_revision
        renderer.stall_event.clear()
        await asyncio.sleep(.3)
        statistics = await asyncio.wait_for(track.get_stats(), 2)
        codecs = [row.codec.codec.mime_type for row in statistics if row.HasField("codec")]
        unique_decoded = list({row["frame_id"]: row for row in decoded}.values())
        gaps_ms = np.diff([row["decode_ns"] for row in unique_decoded])/1e6
        metrics = {"scope": "short-run empirical decode timing; not presentation or tail qualification",
                   "submitted_frames": len(frames), "unique_decoded_frames": len(unique_decoded),
                   "startup_omitted_frame_ids": list(range(1, unique_decoded[0]["frame_id"])) if unique_decoded else None,
                   "ready_elapsed_s": (unique_decoded[0]["decode_ns"]-probe_started_ns)/1e9 if unique_decoded else None,
                   "unique_decode_fps_after_first": (len(unique_decoded)-1)*1e9/(unique_decoded[-1]["decode_ns"]-unique_decoded[0]["decode_ns"]) if len(unique_decoded)>1 else 0,
                   "decode_gap_ms": {p: float(np.percentile(gaps_ms, float(p))) for p in ("50", "95", "99", "100")} if len(gaps_ms) else {}}
        checks = {
            "actual_h264": any("h264" in value.lower() for value in codecs),
            "decoded_original_ns_identity": len(unique_decoded) >= 30 and not errors,
            "unknown_raw_frames_not_eligible": all(row["frame_id"] in expected for row in decoded),
            "asymmetric_crop_and_moving_camera_projection": max(row["error_px"] for row in oracle) <= .25,
            "snapshot_measured_wrists": max(row["wrist_snapshot_error_m"] for row in frames) < 1e-10,
            "optional_blocked_pixels_progress": optional.sent == 0 and optional.superseded >= 30 and len(unique_decoded) >= 30,
            "render_stall_independent_actual_plant": stalled_progress == 50 and stall_elapsed < 1_000_000_000,
        }
    finally:
        await optional.close()
        await owners[1].close()
        await owners[0].close()
        native.close(owners)
        receipts["render_worker"] = renderer.close()
        receipts["native_rooms"] = [owner.phases for owner in owners]
    checks["owned_cleanup"] = not receipts["render_worker"]["alive"] and not receipts["render_worker"]["forced"]
    result = {"checks": checks, "pass": all(checks.values()), "scope": "MuJoCo render and native decode; no headset presentation claim",
              "model_identity": model.identity, "profile_path": str(profile_path), "stereo_profile": asdict(profile),
              "decoded": decoded, "errors": errors, "rejected_raw_decoder_events": raw_rejections,
              "projection_oracle": oracle, "frames": frames,
              "codecs": codecs, "metrics": metrics, "stalled_plant_steps": stalled_progress, "stall_control_elapsed_ns": stall_elapsed,
              "optional_superseded": optional.superseded, "cleanup": receipts}
    (output/"child-results.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps({"pass": result["pass"], "checks": checks, "decoded": len(decoded),
                      "max_projection_error_px": max(row["error_px"] for row in oracle)}), flush=True)
    if not result["pass"]:
        raise SystemExit(1)


def parent(output, profile_path):
    output.mkdir(parents=True, exist_ok=False)
    manifest = {"packages": {name: importlib.metadata.version(name) for name in ("livekit", "livekit-api", "mujoco", "numpy")}, "sources": {}}
    for source in [Path(__file__), ROOT/"tools/qualify_transport.py", profile_path, *(ROOT/"src/teleop_v2").glob("*.py")]:
        relative = source.relative_to(ROOT)
        saved = output/"source"/relative
        saved.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, saved)
        manifest["sources"][str(relative)] = hashlib.sha256(saved.read_bytes()).hexdigest()
    (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    for sock in _free_ports():
        sock.close()
    from teleop_v2.loopback import resolve_server
    server_executable = resolve_server("livekit-server")
    result = {"server_sha256": server_executable["sha256"]}
    server_path = Path(server_executable["path"])
    with tempfile.TemporaryDirectory(prefix="teleop-v2-render-") as directory:
        private = Path(directory)
        cfg = {"key": "candidate-local", "secret": secrets.token_hex(32), "room": "render-"+secrets.token_hex(8), "url": "ws://127.0.0.1:17880"}
        server_config, client_config = private/"server.yaml", private/"client.json"
        server_config.write_text(f"port: 17880\nbind_addresses: [127.0.0.1]\nrtc:\n  tcp_port: 17881\n  port_range_start: 17882\n  port_range_end: 17891\n  use_external_ip: false\nkeys:\n  {cfg['key']}: {cfg['secret']}\nlogging:\n  level: warn\n")
        client_config.write_text(json.dumps(cfg))
        for path in (server_config, client_config):
            path.chmod(0o600)
        with (output/"server.log").open("w") as log:
            server = subprocess.Popen([str(server_path), "--config", str(server_config), "--node-ip", "127.0.0.1"], stdout=log, stderr=subprocess.STDOUT)
            result["owned_server_pid"] = server.pid
            try:
                deadline = time.monotonic()+10
                while time.monotonic() < deadline:
                    if server.poll() is not None:
                        raise RuntimeError("owned server startup")
                    try:
                        with socket.create_connection(("127.0.0.1", 17880), timeout=.1):
                            break
                    except OSError:
                        time.sleep(.05)
                else:
                    raise TimeoutError("server startup")
                process = subprocess.run([sys.executable, __file__, "--child", "--config", str(client_config),
                            "--output", str(output), "--profile", str(profile_path)], text=True, capture_output=True, timeout=60,
                            env={**os.environ, "PYTHONFAULTHANDLER": "1", "RUST_BACKTRACE": "full"})
                (output/"child.stdout").write_text(process.stdout)
                (output/"child.stderr").write_text(process.stderr)
                result["child_exit_code"] = process.returncode
                result["assertion_or_abort"] = any(word in process.stderr for word in ("AssertionError", "panic", "Aborted", "Traceback"))
            finally:
                server.terminate()
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait(timeout=5)
                result["server_exit_code"] = server.returncode
    for sock in _free_ports():
        sock.close()
    result["owned_ports_closed"] = True
    result["pass"] = result["child_exit_code"] == 0 and not result["assertion_or_abort"]
    (output/"results.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result))
    if not result["pass"]:
        raise SystemExit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--child", action="store_true")
    parser.add_argument("--config")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--profile", type=Path, default=ROOT/"profiles/simulation.json")
    args = parser.parse_args()
    if args.child:
        asyncio.run(child(args.config, args.output, args.profile.resolve()))
    else:
        parent(args.output.resolve(), args.profile.resolve())
