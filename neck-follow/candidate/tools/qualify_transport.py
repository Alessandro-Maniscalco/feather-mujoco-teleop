#!/usr/bin/env python3
"""Owned loopback LiveKit qualification. No real camera/plant imports.

Run from candidate root: .venv/bin/python tools/qualify_transport.py
Credentials are fresh per run and stay in a mode-0600 temporary file.
"""
from __future__ import annotations

import argparse
import asyncio
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import secrets
import shutil
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def lifecycle_child(mode: str) -> None:
    # Keep source referenced at module scope until finalization to reproduce
    # Python destruction after the SDK's registered native atexit disposal.
    from livekit import rtc
    from teleop_v2.transport import NativeProcessOwner
    process_owner = NativeProcessOwner() if mode == "process_owned" else None
    global retained_source
    retained_source = rtc.VideoSource(16, 16)
    if mode != "retained":
        asyncio.run(retained_source.aclose())
    if process_owner:
        process_owner.close([])
    print(json.dumps({"phase": "before_process_exit", "mode": mode}), flush=True)


async def native_child(config_path: str) -> None:
    import numpy as np
    from livekit import api, rtc
    from livekit.rtc._proto.video_frame_pb2 import FrameMetadata
    from teleop_v2.transport import NativeProcessOwner, LiveKitOwner, WireIntent, encode_intent, decode_intent
    from teleop_v2.media import LatestOptionalSender

    cfg = json.loads(Path(config_path).read_text())
    def token(identity: str) -> str:
        return api.AccessToken(cfg["key"], cfg["secret"]).with_identity(identity).with_grants(
            api.VideoGrants(room_join=True, room=cfg["room"], can_publish=True,
                            can_subscribe=True, can_publish_data=True)).to_jwt()

    native_process = NativeProcessOwner()
    publisher, subscriber = rtc.Room(), rtc.Room()
    owners = [LiveKitOwner(publisher), LiveKitOwner(subscriber)]
    decoded, received, phases = [], [], []
    decoder_tasks = []
    sources, tracks = [], []
    frames_by_id = {}
    subscribed = asyncio.Event()
    errors = []
    active_generation = owners[1].callbacks.generation

    @subscriber.on("track_subscribed")
    def on_track(track, publication, participant):
        if not owners[1].callbacks.current(active_generation):
            return
        owners[1].retain(track, publication, participant)
        stream = rtc.VideoStream(track, capacity=1, format=rtc.VideoBufferType.RGBA)
        owners[1].streams.append(stream)
        async def consume():
            async for event in stream:
                metadata = event.metadata
                if metadata is None or metadata.frame_id not in frames_by_id:
                    errors.append("decoded_frame_missing_exact_capture_identity")
                    continue
                original = frames_by_id[metadata.frame_id]
                if metadata.user_timestamp != original:
                    errors.append("source_timestamp_changed")
                pixels = np.frombuffer(event.frame.data, dtype=np.uint8).reshape(event.frame.height, event.frame.width, 4)
                left = pixels[:, :event.frame.width//2, :3].mean(axis=(0, 1))
                right = pixels[:, event.frame.width//2:, :3].mean(axis=(0, 1))
                if not (left[0] > left[2]+80 and right[2] > right[0]+80):
                    errors.append("eye_chart_routing")
                decoded.append({"frame_id": metadata.frame_id, "capture_ns": original*1000,
                                "decode_ns": time.monotonic_ns(), "width": event.frame.width,
                                "height": event.frame.height})
        task = asyncio.create_task(consume())
        owners[1].tasks.append(task)
        decoder_tasks.append(task)
        subscribed.set()

    @publisher.on("data_received")
    def on_data(packet):
        if packet.participant is None or packet.participant.identity != "operator" or packet.topic != "teleop.intent.v1":
            errors.append("unexpected_sender_or_topic")
            return
        value = decode_intent(packet.data)
        received.append((value.sequence, value.source_time_ns))

    blocker = asyncio.Event()
    entered = asyncio.Event()
    async def blocked_metadata(value):
        entered.set()
        await blocker.wait()
    optional = LatestOptionalSender(blocked_metadata, timeout_s=10)
    try:
        await publisher.connect(cfg["url"], token("simulator"))
        await subscriber.connect(cfg["url"], token("operator"))
        # A completed join on one client does not establish the peer's roster.
        # Wait for authenticated participant observation; payload identity is
        # never used as a fallback for an unassociated data packet.
        deadline = time.monotonic()+5
        while "operator" not in publisher.remote_participants:
            if time.monotonic() >= deadline:
                raise TimeoutError("operator participant observation")
            await asyncio.sleep(.01)
        phases.append("connected")
        source = rtc.VideoSource(320, 120)
        sources.append(source)
        owners[0].sources.append(source)
        track = rtc.LocalVideoTrack.create_video_track("synthetic_stereo", source)
        tracks.append(track)
        owners[0].retain(track)
        opts = rtc.TrackPublishOptions(source=rtc.TrackSource.SOURCE_CAMERA, simulcast=False,
                video_codec=rtc.VideoCodec.H264,
                video_encoding=rtc.VideoEncoding(max_framerate=30, max_bitrate=1_000_000))
        opts.frame_metadata_features.extend([0, 1])
        publication = await publisher.local_participant.publish_track(track, opts)
        owners[0].retain(publication)
        await asyncio.wait_for(subscribed.wait(), 5)
        optional.start()
        optional.offer(0)
        await asyncio.wait_for(entered.wait(), 1)
        phases.append("optional_metadata_blocked")
        submitted = []
        sent = []
        start = time.monotonic_ns()
        for frame_id in range(1, 91):
            captured = time.monotonic_ns()//1000
            rgba = np.zeros((120, 320, 4), dtype=np.uint8)
            rgba[:, :160, 0] = 220
            rgba[:, 160:, 2] = 220
            rgba[:, :, 1] = frame_id % 64
            rgba[:, :, 3] = 255
            frames_by_id[frame_id] = captured
            source.capture_frame(rtc.VideoFrame(320, 120, rtc.VideoBufferType.RGBA, rgba.tobytes()),
                    timestamp_us=(time.monotonic_ns()-start)//1000,
                    metadata=FrameMetadata(frame_id=frame_id, user_timestamp=captured))
            submitted.append(frame_id)
            optional.offer(frame_id)
            sampled = time.monotonic_ns()
            value = WireIntent("mujoco", cfg["room"], "operator", "left", 1, 0, frame_id,
                               sampled, "same_host", "test-config", "test-model", 1, 1,
                               (0., 0., 0.), (0., 0., 0., 1.), "synthetic-1", frame_id,
                               "asymmetric-chart", sampled, sampled+100_000_000)
            await subscriber.local_participant.publish_data(encode_intent(value), reliable=False,
                                                            topic="teleop.intent.v1")
            sent.append((frame_id, sampled))
            if frame_id == 20:
                print(json.dumps({"phase": "native_active", "decoded_frames": len(decoded)}), flush=True)
            await asyncio.sleep(1/30)
        await asyncio.sleep(.3)
        phases.append("frames_completed_while_metadata_stalled")
        stats = await asyncio.wait_for(track.get_stats(), 2)
        codecs, encoders = [], []
        for row in stats:
            if row.HasField("codec"):
                codecs.append(row.codec.codec.mime_type)
            if row.HasField("outbound_rtp") and row.outbound_rtp.outbound.HasField("encoder_implementation"):
                encoders.append(row.outbound_rtp.outbound.encoder_implementation)
        checks = {
            "unique_decoded_frames": len({row["frame_id"] for row in decoded}) >= 60,
            "exact_original_capture_timestamp": bool(decoded) and not errors,
            "data_original_source_timestamps": len(received) >= 60 and all(item in sent for item in received),
            "optional_metadata_never_completed": optional.sent == 0,
            "optional_pending_bounded": optional.queue.qsize() == 1 and optional.superseded >= 80,
            "actual_h264_observed": any("h264" in mime.lower() for mime in codecs),
        }
    finally:
        closed_at = time.monotonic()
        await optional.close()
        # Receiver streams must stop before publisher/room handles are dropped.
        await owners[1].close()
        await owners[0].close()
        native_process.close(owners)
        cleanup_s = time.monotonic()-closed_at
    checks["bounded_orderly_cleanup"] = cleanup_s < 6 and all(owner.closed for owner in owners)
    result = {"route": "same-host-loopback-LiveKit", "scope": "synthetic stereo decode, not presentation or motion",
              "checks": checks, "phases": phases, "cleanup_phases": [x.phases for x in owners],
              "cleanup_s": cleanup_s, "decoded_frames": len(decoded), "received_intents": len(received),
              "optional_superseded": optional.superseded, "codec_mime_types": codecs,
              "encoder_implementations": encoders, "errors": errors, "decoded": decoded}
    print(json.dumps(result), flush=True)
    if not all(checks.values()):
        raise SystemExit(1)


def _free_ports() -> list[socket.socket]:
    held = []
    try:
        for protocol, ports in ((socket.SOCK_STREAM, (17880, 17881)),
                                (socket.SOCK_DGRAM, range(17882, 17892))):
            for port in ports:
                sock = socket.socket(socket.AF_INET, protocol)
                if protocol == socket.SOCK_STREAM:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(("127.0.0.1", port))
                held.append(sock)
    except Exception:
        for sock in held:
            sock.close()
        raise
    return held


def run_parent(output: Path, repetitions: int) -> None:
    output.mkdir(parents=True, exist_ok=False)
    if not 1 <= repetitions <= 100:
        raise ValueError("repetitions must be 1..100")
    manifest = {"python": sys.version, "route": "owned-loopback-17880-17881-udp17882:17891",
                "sources": {}, "packages": {name: importlib.metadata.version(name)
                    for name in ("livekit", "livekit-api", "livekit-protocol", "numpy")}}
    for source in [Path(__file__), *(ROOT/"src"/"teleop_v2").glob("*.py")]:
        relative = source.relative_to(ROOT)
        saved = output/"source"/relative
        saved.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, saved)
        manifest["sources"][str(relative)] = hashlib.sha256(saved.read_bytes()).hexdigest()
    (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    python = sys.executable
    results = {"lifecycle": [], "native_trials": []}
    for mode in ("retained", "explicit", "process_owned"):
        for index in range(3):
            proc = subprocess.run([python, __file__, "--child", mode], capture_output=True, text=True, timeout=15)
            prefix = output / f"lifecycle-{mode}-{index}"
            prefix.with_suffix(".stdout").write_text(proc.stdout)
            prefix.with_suffix(".stderr").write_text(proc.stderr)
            results["lifecycle"].append({"mode": mode, "index": index, "exit_code": proc.returncode,
                                         "assertion": "AssertionError" in proc.stderr,
                                         "native_abort": "panic" in proc.stderr or proc.returncode == -6})
    from teleop_v2.loopback import resolve_server
    server_executable = resolve_server("livekit-server")
    server_path = Path(server_executable["path"])
    results["server_sha256"] = server_executable["sha256"]
    ports = _free_ports()
    for sock in ports:
        sock.close()
    with tempfile.TemporaryDirectory(prefix="teleop-v2-livekit-") as directory:
        private = Path(directory)
        cfg = {"key": "candidate-local", "secret": secrets.token_hex(32),
               "room": "teleop-v2-"+secrets.token_hex(8), "url": "ws://127.0.0.1:17880"}
        server_config = private / "server.yaml"
        server_config.write_text(f"port: 17880\nbind_addresses: [127.0.0.1]\nrtc:\n  tcp_port: 17881\n  port_range_start: 17882\n  port_range_end: 17891\n  use_external_ip: false\nkeys:\n  {cfg['key']}: {cfg['secret']}\nlogging:\n  level: warn\n")
        os.chmod(server_config, 0o600)
        client_config = private / "client.json"
        client_config.write_text(json.dumps(cfg))
        os.chmod(client_config, 0o600)
        with (output / "server.log").open("w") as server_log:
            server = subprocess.Popen([str(server_path), "--config", str(server_config), "--node-ip", "127.0.0.1"],
                                      stdout=server_log, stderr=subprocess.STDOUT)
            results["owned_server_pid"] = server.pid
            try:
                deadline = time.monotonic()+10
                while time.monotonic() < deadline:
                    if server.poll() is not None:
                        raise RuntimeError("owned server failed to start")
                    try:
                        with socket.create_connection(("127.0.0.1", 17880), timeout=.1):
                            break
                    except OSError:
                        time.sleep(.1)
                else:
                    raise TimeoutError("owned server start")
                for index in range(repetitions):
                    cfg["room"] = "teleop-v2-"+secrets.token_hex(8)
                    client_config.write_text(json.dumps(cfg))
                    proc = subprocess.run([python, __file__, "--child", "native", "--config", str(client_config)],
                                          capture_output=True, text=True, timeout=30)
                    (output / f"native-{index}.stdout").write_text(proc.stdout)
                    (output / f"native-{index}.stderr").write_text(proc.stderr)
                    parsed = json.loads(proc.stdout.splitlines()[-1]) if proc.stdout.strip() else None
                    results["native_trials"].append({"index": index, "exit_code": proc.returncode,
                        "assertion_or_abort": any(x in proc.stderr for x in ("AssertionError", "panic", "Aborted", "Traceback")),
                        "result": parsed})
                    # Forced termination is a separately labeled outcome.
                    # Only this owned child is signaled; the server survives
                    # and the next fresh trial tests reconnection after loss.
                    cfg["room"] = "teleop-v2-"+secrets.token_hex(8)
                    client_config.write_text(json.dumps(cfg))
                    out_path, err_path = output/f"forced-{index}.stdout", output/f"forced-{index}.stderr"
                    with out_path.open("w") as out, err_path.open("w") as err:
                        child = subprocess.Popen([python, __file__, "--child", "native", "--config", str(client_config)],
                                                 stdout=out, stderr=err)
                        deadline = time.monotonic()+15
                        active = False
                        while time.monotonic() < deadline and child.poll() is None:
                            if '"native_active"' in out_path.read_text():
                                active = True
                                break
                            time.sleep(.05)
                        child.terminate()
                        try:
                            child.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            child.kill()
                            child.wait(timeout=3)
                    results.setdefault("forced_trials", []).append({"index": index, "owned_child_pid": child.pid,
                        "active_before_termination": active, "exit_code": child.returncode,
                        "server_still_alive": server.poll() is None})
            finally:
                server.terminate()
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait(timeout=5)
                results["owned_server_exit_code"] = server.returncode
    (output / "results-before-cleanup-check.json").write_text(json.dumps(results, indent=2)+"\n")
    check = _free_ports()
    for sock in check:
        sock.close()
    results["owned_ports_closed"] = True
    # Retained/public-close modes remain diagnostic controls with known faults.
    # Only the explicit process-owner path is the supported candidate route.
    results["pass"] = (all(not x["assertion"] and not x["native_abort"] and x["exit_code"] == 0
                           for x in results["lifecycle"] if x["mode"] == "process_owned")
                       and all(x["exit_code"] == 0 and not x["assertion_or_abort"] for x in results["native_trials"])
                       and all(x["active_before_termination"] and x["exit_code"] < 0 and x["server_still_alive"] for x in results.get("forced_trials", [])))
    (output / "results.json").write_text(json.dumps(results, indent=2)+"\n")
    print(json.dumps({"pass": results["pass"], "evidence": str(output), "native_trials": len(results["native_trials"])}))
    if not results["pass"]:
        raise SystemExit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--child", choices=("retained", "explicit", "process_owned", "native"))
    parser.add_argument("--config")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--repetitions", type=int, default=3)
    args = parser.parse_args()
    if args.child in ("retained", "explicit", "process_owned"):
        lifecycle_child(args.child)
    elif args.child == "native":
        asyncio.run(native_child(args.config))
    else:
        run_parent(args.output or ROOT/"evidence"/("transport-"+time.strftime("%Y%m%d-%H%M%S")), args.repetitions)
