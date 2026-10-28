#!/usr/bin/env python3
"""Exercise the reusable isolated route with real MuJoCo renders and data."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))


def main(output, stall_left=False, actions=False):
    from teleop_v2.domain import FrameReference
    from teleop_v2.loopback import LoopbackTransport
    from teleop_v2.plant import MujocoPlant
    from teleop_v2.rendering import RenderWorker, SceneSnapshot
    from teleop_v2.transport import WireIntent, encode_intent, decode_intent
    from teleop_v2.actions import WireAction, WireAck, encode_action, decode_action, encode_ack
    from teleop_v2.domain import GenerationStamp
    output.mkdir(parents=True, exist_ok=False)
    manifest = {}
    for source in [Path(__file__), *(ROOT/"src/teleop_v2").glob("*.py")]:
        relative = source.relative_to(ROOT)
        saved = output/"source"/relative
        saved.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, saved)
        manifest[str(relative)] = hashlib.sha256(saved.read_bytes()).hexdigest()
    (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    plant = MujocoPlant()
    renderer = RenderWorker(plant.model.xml, plant.model.identity)
    route = None
    events, submitted, sent = [], {}, {}
    sent_actions, sent_acks = {}, {}
    def collect():
        rows = route.poll()
        events.extend(rows)
        for row in rows:
            if row["kind"] == "action":
                action = decode_action(row["data"])
                ack = WireAck(action.action_type, action.action_id, action.sequence, action.robot_id,
                    action.participant_id, action.channel, False, "transport_only_no_authority", time.monotonic_ns(),
                    action.stamp, (0, 0))
                packet = encode_ack(ack)
                sent_acks[action.action_id] = packet
                assert route.offer_ack(packet)
        return rows
    try:
        route = LoopbackTransport(output/"route")
        deadline = time.monotonic()+10
        while time.monotonic() < deadline:
            rows = collect()
            if any(row["kind"] == "ready" for row in rows):
                break
            time.sleep(.01)
        else:
            raise TimeoutError("native route readiness")
        hold = plant.observe().arm_position
        for index in range(1, 61 if stall_left or actions else 41):
            iteration_deadline = time.monotonic()+1/30
            if stall_left and index == 31:
                route.data_stalls["left"].set()
            if actions and index in (10, 31):
                if index == 31:
                    route.control_stalls["send_actions"].set()
                for kind in (("calibrate",) if index == 10 else ("calibrate", "stop")):
                    action_id = f"{kind}-{index}"
                    stamp = GenerationStamp(route.room, 0, 0, "route-config", plant.model.identity, 1, 1)
                    action = WireAction(kind, action_id, "mujoco", "operator", "global", stamp, index,
                                        time.monotonic_ns(), "same_host")
                    packet = encode_action(action)
                    sent_actions[action_id] = packet
                    assert route.offer_action(packet)
            observation = plant.step(hold)
            reference = FrameReference(route.room, index, renderer.profile.identity)
            renderer.offer(SceneSnapshot.from_observation(observation, reference))
            deadline = time.monotonic()+20
            while time.monotonic() < deadline:
                collect()
                frame = renderer.poll()
                if frame:
                    break
                time.sleep(.005)
            else:
                raise TimeoutError("snapshot render")
            submitted[index] = frame.capture
            route.offer_frame(frame)
            for side in ("left", "right"):
                sampled = time.monotonic_ns()
                wire = WireIntent("mujoco", route.room, "operator", side, 1, 0, index, sampled,
                    "same_host", "route-config", plant.model.identity, 1, 1,
                    (0., 0., 0.), (0., 0., 0., 1.), reference.epoch, reference.frame_id,
                    reference.profile_hash, sampled, sampled+100_000_000)
                data = encode_intent(wire)
                sent[(side, index)] = data
                route.offer_intent(data)
            time.sleep(max(0, iteration_deadline-time.monotonic()))
        deadline = time.monotonic()+.5
        while time.monotonic() < deadline:
            collect()
            time.sleep(.01)
    finally:
        transport_receipt = None if route is None else route.close()
        renderer_receipt = renderer.close()
    received = [row for row in events if row["kind"] == "intent"]
    decoded = [row for row in events if row["kind"] == "decoded"]
    rejected = [row for row in events if row["kind"] in ("rejected", "error")]
    checks = {
        "both_authenticated_channels": all(sum(decode_intent(row["data"]).channel == side for row in received) >= 15 for side in ("left", "right")),
        "exact_original_wire_bytes": all(row["participant_id"] == "operator" and row["data"] == sent[(decode_intent(row["data"]).channel, decode_intent(row["data"]).sequence)] for row in received),
        "actual_native_decoded_capture": len(decoded) >= 15 and all(row["capture_ns"] == submitted[row["reference"].frame_id].source.original_ns and row["reference"] == submitted[row["reference"].frame_id].reference for row in decoded),
        "no_unknown_frame_eligible": all(row["reference"].frame_id in submitted for row in decoded),
        "no_native_error": not any(row["kind"] == "error" for row in rejected),
        "bounded_owned_cleanup": not transport_receipt["native_forced"] and transport_receipt["native_exit_code"] == 0 and transport_receipt["owned_ports_closed"] and not renderer_receipt["forced"] and renderer_receipt["exit_code"] == 0,
    }
    if stall_left:
        checks["right_arm_advances_while_left_publish_blocked"] = sum(decode_intent(row["data"]).channel == "right" and decode_intent(row["data"]).sequence > 30 for row in received) >= 10
        checks["pixels_advance_while_left_publish_blocked"] = sum(row["reference"].frame_id > 30 for row in decoded) >= 10
    if actions:
        received_actions = {decode_action(row["data"]).action_id: row for row in events if row["kind"] == "action"}
        received_acks = [row for row in events if row["kind"] == "ack"]
        checks["normal_action_roundtrip"] = "calibrate-10" in received_actions
        checks["stop_independent_blocked_action_publish"] = "stop-31" in received_actions and "calibrate-31" not in received_actions
        checks["authenticated_action_bytes_unchanged"] = all(row["participant_id"] == "operator" and row["data"] == sent_actions[key] for key,row in received_actions.items())
        checks["authenticated_ack_bytes_unchanged"] = len(received_acks) >= 2 and all(row["participant_id"] == "simulator" and row["data"] in sent_acks.values() for row in received_acks)
    result = {"pass": all(checks.values()), "checks": checks, "received_intents": len(received),
              "decoded_frames": len(decoded), "rejections": rejected, "decoded": decoded,
              "transport_cleanup": transport_receipt, "renderer_cleanup": renderer_receipt,
              "scope": "native decode receipt only, never actual headset presentation"}
    def json_value(value):
        if isinstance(value, bytes):
            return {"hex": value.hex()}
        return asdict(value)
    (output/"results.json").write_text(json.dumps(result, indent=2, default=json_value)+"\n")
    print(json.dumps({"pass": result["pass"], "checks": checks, "intents": len(received), "decoded": len(decoded)}))
    if not result["pass"]:
        raise SystemExit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--stall-left", action="store_true")
    parser.add_argument("--actions", action="store_true")
    args = parser.parse_args()
    main(args.output.resolve(), args.stall_left, args.actions)
