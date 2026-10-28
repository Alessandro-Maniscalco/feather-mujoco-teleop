"""Real actuator/worker integration diagnostic with explicitly virtual input/view.

Run with --profile and --initial-condition for an explicitly declared diagnostic.
The default baseline is allowed to reject; it is never silently overridden.
"""
from __future__ import annotations
import argparse
from array import array
from dataclasses import asdict, is_dataclass
import base64
import copy
from collections import deque
import gc
import threading
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import sys
import time

import numpy as np

from teleop_v2.diagnostics import TraceSink
from teleop_v2.domain import FrameReference, PresentedFrame, SourceTime
from teleop_v2.evidence import Trial, atomic_json
from teleop_v2.mapping import GrabMapping, Pose, matrix_quaternion
from teleop_v2.media import Capture, EyeGeometry
from teleop_v2.runtime import SimulationRuntime, CHANNELS
from teleop_v2.transport import ClockProof, WireIntent, decode_intent, encode_intent, to_domain_intent, intent_from_owned_event
from scripted_operator import ChannelTrajectory, ScriptedOperator
from source_process import ProcessOperator
from native_route import NativeRoute
from action_route import NativeActions
from owner_heap import FrozenHistory, StartupHeap
from qualification_affinity import QualificationAffinity
from fault_policy import FaultSchedule, OwnedFault, SubstepTrace, worker_fault_oracle, substep_safety_oracle
from transport_fault_oracles import transport_fault_oracle
from source_fault import SourcePause, SourcePauseSchedule, source_fault_oracle
from handoff_accounting import POLICY as HANDOFF_POLICY, finalize_latest_handoffs
from terminal_counter_policy import POLICY as TERMINAL_COUNTER_POLICY
from teleop_v2.ingress_history import qualified_history, POLICY as POSE_HISTORY_POLICY
from teleop_v2.camera_mount import HEAD_MOUNT,HEAD_CALIBRATION
from fault_completion import complete_fault_result
from runtime_oracles import integration_oracles, delivery_counters_oracle, action_completion_oracle, SCHEDULE
from streaming_oracles import streaming_oracles, make_reference_fk

ROOT = Path(__file__).resolve().parents[1]


def delivery_snapshot(wire_actions,route):
    snapshot=wire_actions.client.snapshot
    counters=(wire_actions.client.counters_snapshot() if hasattr(wire_actions.client,"counters_snapshot")
        else {"sample_ns":None,"parent":{},"child":{name:getattr(snapshot,name) for name in
            ("sent","send_offer_rejected","local_command_rejected","pending_expired","accepted_acks","rejected_acks")}})
    return {"taken_ns":time.monotonic_ns(),"source_sample_ns":counters["sample_ns"],
        "source":counters["child"],"parent_source":counters["parent"],
        "owner":{"input_offer_drops":wire_actions.input_offer_drops,"ack_offer_drops":wire_actions.ack_offer_drops},
        "transport":route.transport.counters_snapshot()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile", default=str(ROOT / "profiles/simulation.json"))
    parser.add_argument("--initial-condition")
    parser.add_argument("--name")
    parser.add_argument("--duration", type=float, default=10.)
    parser.add_argument("--input-hz", type=float, default=60.)
    parser.add_argument("--owner-heap", choices=("automatic", "frozen-startup"), default="automatic")
    parser.add_argument("--activation-lead", type=int, default=1)
    parser.add_argument("--media", choices=("virtual", "native"), default="native")
    parser.add_argument("--lifecycle", choices=("direct", "wire"), default="wire")
    parser.add_argument("--source-mode", choices=("thread", "process"), default="process")
    parser.add_argument("--controller-mode", choices=("position_only", "velocity_feedforward"), default="position_only")
    parser.add_argument("--pattern", choices=("step", "z-ramp", "motion-course"), default="step")
    parser.add_argument("--motion-policy", choices=("position_target", "resolved_rate_regression_v1"), default="position_target")
    parser.add_argument("--planning-policy", choices=("independent_latest", "serialized_fair_v1"), default="independent_latest")
    parser.add_argument("--fault", choices=("worker-stall", "worker-death", "transport-stall", "transport-death", "source-stall"))
    parser.add_argument("--fault-channel", choices=CHANNELS, default="left")
    parser.add_argument("--fault-duration-ms", type=int, choices=(5,20,50,100,200,500,1000), default=500)
    parser.add_argument("--qualification-affinity", choices=("natural", "split-owner-core"))
    parser.add_argument("--qualification-owner-cpu", type=int)
    args = parser.parse_args()
    course = args.pattern == "motion-course"
    if course and (args.duration != 14 or args.fault is not None or args.input_hz != 60
            or (args.media,args.lifecycle,args.source_mode) != ("native","wire","process")):
        parser.error("Motion course is exactly14s,60Hz,native/wire/process with no injected fault")
    if args.qualification_owner_cpu is not None and args.qualification_affinity is None:
        parser.error("Explicit owner CPU requires the qualification affinity experiment")
    if args.qualification_affinity is not None and (args.media != "native" or args.source_mode != "process" or args.fault is not None):
        parser.error("Affinity comparison requires the native process-source workload without injected faults")
    if args.fault is not None and (args.duration < 4 or args.pattern != "z-ramp"):
        parser.error("Moving faults require at least4s and z-ramp")
    if args.fault is not None and args.fault.startswith("transport-") and args.media != "native":
        parser.error("Transport faults require the owned native route")
    if args.fault == "transport-stall" and args.fault_duration_ms != 500:
        parser.error("Initial transport-stall qualification requires500ms")
    if args.fault == "worker-stall" and args.fault_duration_ms not in (5,20,100,500):
        parser.error("Worker stall matrix uses5/20/100/500ms")
    if args.fault == "source-stall" and (args.fault_duration_ms not in (50,100,200,500,1000)
            or (args.media,args.lifecycle,args.source_mode) != ("native","wire","process")):
        parser.error("Source stall matrix requires50/100/200/500/1000ms and native/wire/process")
    schedule = dict(SCHEDULE)
    if args.fault is not None or course:
        schedule = {name: value if name == "first_grab" else 1e9 for name,value in SCHEDULE.items()}
    if not math.isfinite(args.duration) or not 0 < args.duration <= 60:
        parser.error("This bounded diagnostic supports at most60s; endurance requires its own nominal workload")
    if args.source_mode == "process" and args.media != "native":
        parser.error("Process source qualification requires the owned native send endpoints")
    if args.lifecycle == "wire" and args.media != "native":
        parser.error("Authenticated lifecycle qualification requires the native route")
    name = args.name or "runtime-" + datetime.now(timezone.utc).strftime("%Y%m%dt%H%M%S%f")
    from motion_course_oracles import CRITERION as COURSE_CRITERION, course_criteria, motion_course_oracle
    course_profile=json.loads(Path(args.profile).read_text())
    course_spec=course_criteria(course_profile,round(course_profile['executor_period_s']*1e9)) if course else None
    lifecycle_streaming=args.pattern=='z-ramp' and args.fault is None
    from streaming_oracles import streaming_criteria
    streaming_spec=streaming_criteria(course_profile) if lifecycle_streaming else None
    trial = Trial(ROOT, name, route=("owned loopback LiveKit pose/action/ack data, H264 and MuJoCo EGL" if args.lifecycle == "wire" else "owned loopback LiveKit pose-intent data/H264 and MuJoCo EGL; lifecycle actions directly to executor") if args.media == "native" else "same-host executor and isolated planner processes; encoded protocol through in-process receiver",
        substitutions=["scripted controllers", "scripted virtual presentation acknowledgments; no actual headset display",
                       "actual MuJoCo EGL/H264 pixels" if args.media == "native" else "virtual capture metadata only, no pixels",
                       "MuJoCo dynamics", "synthetic base-frame mapping calibration"], configuration={**vars(args), "schedule_s":schedule,
                       "latest_handoff_policy":HANDOFF_POLICY if args.media=="native" and args.lifecycle=="wire" else None,
                       "terminal_counter_policy":TERMINAL_COUNTER_POLICY if args.fault=="transport-death" else None,
                       "original_pose_history":POSE_HISTORY_POLICY if args.media=="native" else None,
                       "camera_mount":{"identity":HEAD_MOUNT,**dict(HEAD_CALIBRATION)} if args.media=="native" else None,
                       "streaming_criterion":streaming_spec,
                       "motion_course":course_spec})
    for relative in trial.manifest["files"]:
        destination = trial.path / "source" / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / relative, destination)
    for relative in trial.manifest["runtime_artifacts"]:
        destination = trial.path / "runtime-artifacts" / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / relative, destination)
    shutil.copyfile(args.profile, trial.path / "selected-profile.json")
    initial = None
    if args.initial_condition:
        shutil.copyfile(args.initial_condition, trial.path / "initial-condition.json")
        initial = json.loads((trial.path / "initial-condition.json").read_text())["qpos"]
    sink = TraceSink(trial.path / "diagnostics", max_events=8192)
    runtime = None
    operator = None
    route = None
    wire_actions = None
    fault = None
    substeps = None
    affinity = None
    result = {"behavior": "Incomplete", "usability": "Incomplete", "gate": "diagnostic, not G1 acceptance"}
    history_ingress={"policy":POSE_HISTORY_POLICY,"admitted_packets":0,"valid_windows":0,
                     "invalid_windows":0,"maximum_samples":0}
    heap = StartupHeap(args.owner_heap)
    gc_events = deque(maxlen=8192)
    gc_event_count = 0
    def gc_callback(phase, info):
        nonlocal gc_event_count
        gc_event_count += 1
        gc_events.append((time.monotonic_ns(), time.thread_time_ns(), threading.get_ident(),
            phase, info["generation"], info.get("collected", 0), info.get("uncollectable", 0)))
    gc.callbacks.append(gc_callback)
    try:
        construction_started_ns = time.monotonic_ns()
        runtime = SimulationRuntime(profile_path=trial.path / "selected-profile.json", initial_qpos=initial, trace=sink,
            activation_lead_ticks=args.activation_lead, controller_mode=args.controller_mode,
            motion_policy=args.motion_policy, planning_policy=args.planning_policy,
            worker_progress_channel=args.fault_channel if args.fault == "worker-death" else None,
            worker_archive_dir=trial.path / "worker-archive")
        result.update(profile_admitted=runtime.profile_admitted, model_identity=runtime.model.identity,
                      qualification=runtime.profile.raw["qualification"])
        if not runtime.profile_admitted:
            result.update(verdict="Fail", behavior="Fail", reason="initial_scene_clearance_rejected", preflight=runtime.preflight)
            return finish(trial, result, runtime, sink)
        ready_started = time.monotonic()
        for worker in runtime.workers.values():
            if not worker.ready.wait(max(0., 15 - (time.monotonic() - ready_started))):
                raise RuntimeError("planner_not_ready_15s")
        if args.fault is not None and args.fault.startswith("worker-"):
            fault = OwnedFault(FaultSchedule(args.fault, args.fault_channel, args.fault_duration_ms), runtime)
        if args.fault == "source-stall":
            fault = SourcePause(SourcePauseSchedule(args.fault_channel, args.fault_duration_ms))
        if args.fault is not None or course or lifecycle_streaming:
            substeps = SubstepTrace(runtime, int(args.duration*500)+100)
        supervisor = runtime.supervisor
        participant, session = "operator", "diagnostic-session"
        now = time.monotonic_ns()
        assert supervisor.connect(participant, session, now, authenticated=True)
        if args.lifecycle == "direct":
            for channel in CHANNELS:
                supervisor.set_tracking(channel, True, now)
                supervisor.grip(channel, False, participant, session, now)
            assert supervisor.calibrate(participant, session, now)
        if args.media == "native":
            route = NativeRoute(runtime, trial.path / "native-route")
            if args.fault is not None and args.fault.startswith("transport-"):
                fault = OwnedFault(FaultSchedule(args.fault, args.fault_channel, args.fault_duration_ms), runtime, route)
        else:
            runtime.registry.begin_epoch("virtual-capture")
        proof = ClockProof("local-monotonic", 0, 0, now, now + 60_000_000_000, drift_ppm=0)
        if args.lifecycle == "wire":
            wire_actions = NativeActions(runtime, route, proof, input_hz=args.input_hz, source_mode=args.source_mode)
        eye = EyeGeometry(320, 240, 250., 250., 160., 120.)
        identity = tuple(np.eye(4).ravel())
        controller_anchor = Pose((0., 0., 0.), (0., 0., 0., 1.))
        mappings, movement_start_ns, shown = {}, {}, None
        received_goals = {}
        operator = (ProcessOperator(args.input_hz,sender=route.transport.intent_sender())
            if args.source_mode == "process" else ScriptedOperator(args.input_hz, send=None if route is None else route.transport.offer_intent))
        records = FrozenHistory(max_records=6100,max_record_bytes=32768,max_total_bytes=67_108_864)
        owner_wall_times, owner_cpu_times = array("Q"), array("Q")
        actions = []
        flags = set()
        heap.prepare(disarmed=not any(c.grabbed for c in supervisor.channels.values()))
        if route is not None:
            warmup_started = time.monotonic()
            warmup_tick = time.monotonic_ns()
            while shown is None or not route.ready or not supervisor.healthy or not runtime.timing_ready or (wire_actions is not None and not wire_actions.ready):
                time.sleep(max(0., (warmup_tick-time.monotonic_ns())/1e9))
                now = time.monotonic_ns()
                runtime.step()
                _, decoded = route.poll(time.monotonic_ns())
                if decoded:
                    current = time.monotonic_ns()
                    shown = PresentedFrame(decoded[-1]["reference"], current, current+2_000_000_000)
                    if wire_actions is None:
                        supervisor.present(shown, participant, session, current)
                    else:
                        wire_actions.present(shown)
                if wire_actions is not None:
                    wire_actions.pump(time.monotonic_ns())
                if time.monotonic()-warmup_started > 15:
                    raise TimeoutError("native_media_readiness_15s")
                warmup_tick += runtime.period_ns
                if time.monotonic_ns()-warmup_tick > runtime.period_ns:
                    warmup_tick = time.monotonic_ns()+runtime.period_ns
            result["native_media_readiness_s"] = time.monotonic()-warmup_started
            now = time.monotonic_ns()
            if wire_actions is None:
                for channel in CHANNELS:
                    supervisor.grip(channel, False, participant, session, now)
                assert supervisor.calibrate(participant, session, now)
        if args.qualification_affinity is not None:
            affinity = QualificationAffinity(args.qualification_affinity, args.qualification_owner_cpu)
            affinity.apply(disarmed=not any(c.grabbed for c in supervisor.channels.values()))
            atomic_json(trial.path / "affinity-start.json", affinity.receipt)
        result["runtime_ready_ns"] = time.monotonic_ns()
        result["runtime_readiness_s"] = (result["runtime_ready_ns"]-construction_started_ns)/1e9
        result["startup_stats"] = copy.deepcopy(runtime.stats)
        delivery_before = None if wire_actions is None else delivery_snapshot(wire_actions,route)
        if substeps is not None:
            substeps.enabled = True
        start = time.monotonic_ns()
        next_tick, next_capture = start, start
        frame_id = 0
        while time.monotonic_ns() - start < args.duration * 1e9:
            remaining = next_tick - time.monotonic_ns()
            if remaining > 0:
                time.sleep(remaining / 1e9)
            now = time.monotonic_ns()
            elapsed = (now - start) / 1e9
            native_packets = []
            poll_wall_start, poll_cpu_start = time.monotonic_ns(), time.thread_time_ns()
            owner_cycle_start_ns, owner_cycle_cpu_start_ns = poll_wall_start, poll_cpu_start
            if isinstance(fault, SourcePause):
                fault.advance(now, elapsed, runtime, route)
            if route is not None:
                native_packets, decoded = route.poll(now)
                now = time.monotonic_ns()
                elapsed = (now - start) / 1e9
                if decoded and elapsed < schedule["video_freeze"]:
                    shown = PresentedFrame(decoded[-1]["reference"], now, now+2_000_000_000)
                    if wire_actions is None:
                        supervisor.present(shown, participant, session, now)
                    else:
                        wire_actions.present(shown)
                    route.record({"kind": "virtual_presentation", "frame_id": shown.reference.frame_id,
                                       "presented_ns": now, "capture_ns": decoded[-1]["capture_ns"]})
            elif now >= next_capture:
                frame_id += 1
                reference = FrameReference("virtual-capture", frame_id, "virtual-stereo-geometry")
                capture = Capture(reference, SourceTime("local-monotonic", now, now, now+10_000_000_000),
                                  runtime.model.identity, "virtual-world-mount", eye, eye, identity, identity)
                runtime.registry.register(capture)
                # Deliberately keep capturing after the scripted freeze while presentation freezes.
                if elapsed < schedule["video_freeze"]:
                    shown = PresentedFrame(reference, now, now+2_000_000_000)
                    supervisor.present(shown, participant, session, now)
                next_capture += 33_333_333
            poll_wall_ns, poll_cpu_ns = time.monotonic_ns()-poll_wall_start, time.thread_time_ns()-poll_cpu_start

            action_wall_start, action_cpu_start = time.monotonic_ns(), time.thread_time_ns()
            if wire_actions is not None:
                wire_actions.pump(time.monotonic_ns())
            action_wall_ns = time.monotonic_ns()-action_wall_start
            action_cpu_ns = time.thread_time_ns()-action_cpu_start
            now = time.monotonic_ns()
            elapsed = (now-start)/1e9

            def acquire(label):
                received_goals.clear()
                if wire_actions is not None:
                    mappings.clear()
                    movement_start_ns.clear()
                    wire_actions.acquire(label, now)
                    return
                poses = runtime.model.wrist_poses(runtime.last_observation.qpos)
                for channel in CHANNELS:
                    supervisor.grip(channel, True, participant, session, now)
                    transform = poses[channel]
                    anchor = Pose(tuple(transform.translation), matrix_quaternion(transform.rotation))
                    geometry_qualified = True  # Explicit virtual fixture only.
                    geometry = {"substitution": "virtual geometry decision"}
                    if route is not None:
                        capture = None if shown is None else runtime.registry.capture(shown.reference)
                        geometry_qualified = capture is not None and capture.model_hash == runtime.model.identity and bool(capture.wrists_world)
                        if geometry_qualified:
                            saved = next(row for row in capture.wrists_world if row[0] == channel)
                            drift = float(np.linalg.norm(np.asarray(saved[1])-runtime.last_observation.wrists[channel][0]))
                            old_rotation = np.asarray(saved[2]).reshape(3,3)
                            current_rotation = runtime.last_observation.wrists[channel][1]
                            angular_drift = float(np.arccos(np.clip((np.trace(old_rotation.T@current_rotation)-1)/2,-1,1)))
                            geometry_qualified = drift <= .005 and angular_drift <= np.deg2rad(2)
                            geometry = {"capture_frame_id": shown.reference.frame_id, "measured_capture_drift_m": drift,
                                        "angular_drift_rad": angular_drift, "allowed_angular_drift_rad": float(np.deg2rad(2)),
                                        "allowed_drift_m": .005, "selection": "scripted exact wrist ring; actual eye selection unavailable"}
                    ack = supervisor.begin_grab(channel, label+channel, participant, supervisor.stamp(channel), anchor,
                        supervisor.channels[channel].observation.sequence, now, geometry_qualified=geometry_qualified)
                    actions.append({"action": label, "channel": channel, "accepted": ack is not None, "time_ns": now,
                                    "geometry": geometry})
                    mappings.pop(channel, None)
                    if ack:
                        mappings[channel] = GrabMapping(anchor, controller_anchor, tuple(map(tuple, np.eye(3))))
                        movement_start_ns[channel] = now

            if elapsed >= schedule["first_grab"] and "first-grab" not in flags:
                acquire("first-grab")
                flags.add("first-grab")
            if course and elapsed >= COURSE_CRITERION['release_s'] and "course-release" not in flags:
                wire_actions.release(CHANNELS, now)
                actions.append({"action":"course-release","time_ns":now})
                flags.add("course-release")
            if elapsed >= schedule["left_release"] and "release" not in flags:
                if wire_actions is None:
                    supervisor.grip("left", False, participant, session, now)
                else:
                    wire_actions.release(("left",), now)
                flags.add("release")
            if elapsed >= schedule["stop"] and "stop" not in flags:
                if wire_actions is None:
                    supervisor.button_b(True, participant, session, now)
                else:
                    wire_actions.button_b(True, now)
                flags.add("stop")
                actions.append({"action": "stop", "time_ns": now, "label": supervisor.status_label})
            if elapsed >= schedule["stop_release"] and "stop-release" not in flags:
                if wire_actions is None:
                    for channel in CHANNELS:
                        supervisor.grip(channel, False, participant, session, now)
                    supervisor.button_b(False, participant, session, now)
                else:
                    wire_actions.release(CHANNELS, now)
                    wire_actions.button_b(False, now)
                flags.add("stop-release")
            if elapsed >= schedule["reset_hold"] and "reset-hold" not in flags:
                if wire_actions is None:
                    supervisor.button_b(True, participant, session, now)
                else:
                    wire_actions.button_b(True, now)
                flags.add("reset-hold")
                actions.append({"action": "reset-hold", "time_ns": now, "label": supervisor.status_label})
            if elapsed >= schedule["reset_release"] and "reset-release" not in flags:
                if wire_actions is None:
                    request = supervisor.button_b(False, participant, session, now)
                    accepted = request is not None and supervisor.acknowledge_reset(request, now)
                    actions.append({"action": "reset", "time_ns": now, "accepted": accepted, "label": supervisor.status_label})
                else:
                    wire_actions.button_b(False, now)
                flags.add("reset-release")
            if elapsed >= schedule["second_grab"] and "second-grab" not in flags:
                acquire("second-grab")
                flags.add("second-grab")

            input_wall_start, input_cpu_start = time.monotonic_ns(), time.thread_time_ns()
            client_snapshot = None
            if wire_actions is not None:
                for grant in wire_actions.acquisitions(shown, now):
                    mappings[grant.channel] = GrabMapping(grant.anchor, controller_anchor, tuple(map(tuple, np.eye(3))))
                    movement_start_ns[grant.channel] = now
                client_snapshot = wire_actions.client.snapshot
                if client_snapshot.last_reset_serial is not None and "reset-ack" not in flags:
                    actions.append({"action":"reset", "time_ns":now, "accepted":True,
                        "reset_serial":client_snapshot.last_reset_serial, "label":supervisor.status_label})
                    flags.add("reset-ack")

            configuration = {}
            for channel in CHANNELS:
                if channel in mappings:
                    if wire_actions is None:
                        enabled, stamp = supervisor.channels[channel].grabbed, supervisor.stamp(channel)
                    else:
                        grant = client_snapshot.authority(channel, now)
                        enabled = grant is not None
                        stamp = client_snapshot.channel_stamp(channel)
                    enabled = enabled and not (channel == "left" and schedule["left_loss"] <= elapsed < schedule["second_grab"])
                    configuration[channel] = ChannelTrajectory(supervisor.robot_id, participant, stamp,
                        mappings[channel], movement_start_ns[channel], args.pattern, enabled,
                        fault.window_for(channel) if isinstance(fault, SourcePause) else None)
            operator.configure(configuration, shown)
            input_wall_ns = time.monotonic_ns()-input_wall_start
            input_cpu_ns = time.thread_time_ns()-input_cpu_start
            ingress_wall_start, ingress_cpu_start = time.monotonic_ns(), time.thread_time_ns()
            incoming = [{"data": packet, "participant_id": participant} for packet in operator.poll()] if route is None else native_packets
            for delivered in incoming:
                received = time.monotonic_ns()
                wire = decode_intent(delivered["data"]) if route is None else intent_from_owned_event(delivered)
                intent = to_domain_intent(wire, proof, received,
                    expected_robot_id=supervisor.robot_id, authenticated_participant=delivered["participant_id"])
                admitted = supervisor.submit_intent(intent, received)
                if admitted and route is not None and args.motion_policy != "position_target":
                    history_ingress["admitted_packets"]+=1
                    history=qualified_history(delivered,intent,proof,received,supervisor,
                        clock_rate_bound_ppm=runtime.history_clock_rate_bound_ppm)
                    if history is None:
                        history_ingress["invalid_windows"]+=1
                        runtime._source_histories[intent.channel].reset()
                    else:
                        history_ingress["valid_windows"]+=1
                        history_ingress["maximum_samples"]=max(history_ingress["maximum_samples"],len(history.snapshot()))
                        runtime._source_histories[intent.channel]=history
                previous_goal = received_goals.get(intent.channel)
                if previous_goal is None or intent.source.original > previous_goal["sample_ns"]:
                    received_goals[intent.channel] = {"position": intent.goal.position,
                        "orientation": intent.goal.orientation, "sample_ns": intent.source.original,
                        "received_ns": received, "admitted": admitted, "sequence": intent.sequence,
                        "stamp": asdict(intent.stamp)}
            ingress_wall_ns = time.monotonic_ns()-ingress_wall_start
            ingress_cpu_ns = time.thread_time_ns()-ingress_cpu_start
            executor_wall_start = time.monotonic_ns()
            executor_cpu_start = time.thread_time_ns()
            observation = runtime.step(owner_started_ns=owner_cycle_start_ns)
            executor_cpu_ns = time.thread_time_ns()-executor_cpu_start
            executor_wall_ns = time.monotonic_ns()-executor_wall_start
            if isinstance(fault, OwnedFault):
                # Inject against this cycle's actual measurement, before the
                # owner sleeps. The independent timer and 15ms moving-sample
                # oracle remain unchanged; this work stays in owner timing.
                fault_now = time.monotonic_ns()
                fault.advance(fault_now, (fault_now-start)/1e9, runtime, route)
            references = np.concatenate([runtime.references[c].state.position for c in CHANNELS])
            presented_capture = None if shown is None else runtime.registry.resolve(shown.reference)
            archived = records.append({"time_ns": observation.sample_ns, "elapsed_s": elapsed,
                "simulation_time_s": observation.simulation_time_s,
                "executor_call_wall_ns": executor_wall_ns, "executor_thread_cpu_ns": executor_cpu_ns,
                "scheduler_lateness_ns": max(0, executor_wall_start-next_tick),
                "media_poll_wall_ns": poll_wall_ns, "media_poll_thread_cpu_ns": poll_cpu_ns,
                "action_dispatch_wall_ns": action_wall_ns, "action_dispatch_thread_cpu_ns": action_cpu_ns,
                "input_configuration_wall_ns": input_wall_ns, "input_configuration_thread_cpu_ns": input_cpu_ns,
                "intent_ingress_wall_ns": ingress_wall_ns, "intent_ingress_thread_cpu_ns": ingress_cpu_ns,
                "owner_cycle_started_ns": owner_cycle_start_ns,
                "position": observation.arm_position.tolist(), "velocity": observation.arm_velocity.tolist(),
                "plant_qpos": observation.qpos.tolist(),
                "measured_wrists_base": {c: {"position": position.tolist(), "rotation": rotation.tolist()}
                    for c in CHANNELS for position, rotation in (observation.wrist_in_base(c),)},
                "movement_start_ns": dict(movement_start_ns),
                "requested_goals": {c: {**goal, "enabled": c in configuration and configuration[c].enabled}
                    for c,goal in received_goals.items()},
                "requested_goal_scope": "received controller intent at its original source sample",
                "acceleration": observation.arm_acceleration.tolist(), "reference": references.tolist(),
                "reference_velocity": np.concatenate([runtime.references[c].state.velocity for c in CHANNELS]).tolist(),
                "reference_acceleration": np.concatenate([runtime.references[c].state.acceleration for c in CHANNELS]).tolist(),
                "committed_sources": {c: None if source is None else asdict(source)
                    for c, source in getattr(runtime, "committed_sources", {}).items()},
                "label": supervisor.status_label, "healthy": supervisor.healthy,
                "modes": {c: runtime.references[c].mode for c in CHANNELS},
                "reasons": {c: supervisor.channels[c].reason for c in CHANNELS},
                "deadline_ns": {c: runtime.references[c].deadline_ns for c in CHANNELS},
                "authoritative_presented_frame": None if supervisor.presentation is None else asdict(supervisor.presentation),
                "authoritative_presented_capture_ns": None if supervisor.presentation is None or runtime.registry.resolve(supervisor.presentation.reference) is None else runtime.registry.resolve(supervisor.presentation.reference).original,
                "presented_frame": None if shown is None else shown.reference.frame_id,
                "presented_capture_ns": None if presented_capture is None else presented_capture.original,
                # Preserve the exact final2ms acquisition for offline report
                # checks. A second observe() here needlessly refreshes MuJoCo
                # dynamics and would use a different acquisition than the row.
                "actuator_force": observation.actuator_force.tolist(),
                "joint_effort": observation.arm_effort.tolist()})
            if archived:
                owner_wall_times.append(time.monotonic_ns()-owner_cycle_start_ns)
                owner_cpu_times.append(time.thread_time_ns()-owner_cycle_cpu_start_ns)
            next_tick += runtime.period_ns
            if now-next_tick > runtime.period_ns:
                next_tick = now + runtime.period_ns  # Never burst physics to hide missed wall deadlines.
        nominal_end_ns=time.monotonic_ns()
        if affinity is not None:
            affinity.capture_end()
        # No further pose polling occurs after the measured input window.
        # Stop sampling before fault cleanup or trace compression can block.
        # The separate action client remains alive for its bounded ACK drain.
        operator.request_close()
        if substeps is not None:
            substeps.enabled = False
        if wire_actions is not None:
            counter_deadline=nominal_end_ns+200_000_000
            while True:
                route.poll(time.monotonic_ns())
                wire_actions.pump(time.monotonic_ns())
                delivery_after=delivery_snapshot(wire_actions,route)
                # Complete the bounded drain even once counters are fresh:
                # fresh counters alone do not forward the final in-flight ACKs.
                if time.monotonic_ns()>=counter_deadline:break
                time.sleep(.002)
            delivery_checks,delivery_evidence=delivery_counters_oracle(delivery_before,delivery_after,nominal_end_ns)
            result["delivery_counters"]=delivery_evidence
        # Stop both producers before waiting for either owned process to exit.
        # Otherwise the still-running source can fill an unconsumed receiver.
        operator.request_close()
        if wire_actions is not None:
            wire_actions.request_close()
        result["operator"] = operator.close()
        operator = None
        if wire_actions is not None:
            actions.extend(wire_actions.outcomes)
            result["action_route"] = wire_actions.close()
            wire_actions = None
        if fault is not None:
            fault.close()
        result["qualification_trace"] = records.receipt()
        records = [{**row,"owner_cycle_wall_ns":owner_wall_times[i],
            "owner_cycle_thread_cpu_ns":owner_cpu_times[i]} for i,row in enumerate(records)]
        for row in records:
            row['limits'] = runtime.plant.measurement_constraints(row['position'], row['velocity'],
                row['acceleration'], row['actuator_force'], row['joint_effort'])
        result.update(stats=runtime.stats, measured_substep_peaks=runtime.measured_peak, actions=actions, scenario_duration_s=(time.monotonic_ns()-start)/1e9,
            samples=len(records),
            peak_tracking_rad=float(np.max(np.abs(np.array([r["position"] for r in records])-np.array([r["reference"] for r in records])))),
            all_measured_constraints=all(all(r["limits"].values()) for r in records),
            all_healthy=all(r["healthy"] for r in records), final_label=supervisor.status_label)
        atomic_json(trial.path / "observations.json", records)
        atomic_json(trial.path / "events.json", [asdict(e) for e in supervisor.events])
        checks = {"qualification_trace_complete": result["qualification_trace"]["drops"] == 0,
                  "both_arms_commit": all(runtime.stats["arm_commits"][c] > 0 for c in CHANNELS),
                  "healthy_throughout": result["all_healthy"],
                  "no_nominal_guard_faults": runtime.stats["guard_faults"] == result["startup_stats"]["guard_faults"],
                  "operator_closed_cleanly": not result["operator"]["alive"] and result["operator"]["failure"] is None
                      and result["operator"].get("source_exit_code",0) == 0 and not result["operator"].get("source_forced",False),
                  "operator_evidence_complete": result["operator"]["timestamps_truncated"] == 0
                      and result["operator"].get("suppressed_ticks_truncated",0) == 0,
                  "no_operator_offer_loss": result["operator"]["dropped"] == 0,
                  "measured_profile": result["all_measured_constraints"],
                  "tracking_bound": result["peak_tracking_rad"] <= runtime.profile.raw["tracking_error_rad"],
                  "reset_completed": any(a["action"] == "reset" and a["accepted"] for a in actions),
                  "local_ready_within15s": result["runtime_readiness_s"] <= 15.,
                  "no_nominal_owner_cycle_overruns": all(r["owner_cycle_wall_ns"] <= runtime.owner_budget_ns for r in records),
                  "no_nominal_executor_overruns": runtime.stats["work_budget_overruns"] == result["startup_stats"]["work_budget_overruns"],
                  "no_nominal_missed_ticks": runtime.stats["missed_ticks"] == result["startup_stats"]["missed_ticks"]}
        from runtime_oracles import owner_timing_oracle
        timing_checks,timing_evidence=owner_timing_oracle(records,runtime.profile.raw)
        checks.update(timing_checks);result['owner_timing']=timing_evidence
        if course:
            # This additional declared streaming workload contains no reset;
            # the original lifecycle/reset workflow stays a separate gate.
            checks.pop("reset_completed")
            scenario_checks, scenario_evidence = motion_course_oracle(records, actions, runtime.profile.raw,
                result['action_route']['client']['history'], period_ns=runtime.period_ns,
                substeps=substeps,actuator_ids=runtime.model.actuator_ids,
                reference_limits={"velocity":runtime.profile.reference_velocity,
                    "acceleration":runtime.profile.reference_acceleration,"jerk":runtime.profile.reference_jerk})
            safety_checks, safety_evidence = substep_safety_oracle(substeps, runtime.profile.raw)
            scenario_checks.update(safety_checks)
            scenario_checks['course_2ms_trace_complete'] = bool(substeps.count>1 and substeps.drops==0
                and np.all(np.diff(substeps.times[:substeps.count,1])==2_000_000)
                and np.all(np.diff(substeps.times[:substeps.count,0])>0))
            scenario_evidence['substep_safety'] = safety_evidence
            result['motion_course'] = scenario_evidence
        elif fault is None:
            scenario_checks, scenario_evidence = integration_oracles(records, actions, runtime.profile.raw)
            if args.lifecycle=='wire':
                from runtime_oracles import received_stop_oracle
                stop_checks,stop_evidence=received_stop_oracle(actions,runtime.profile.raw)
                scenario_checks.update(stop_checks);scenario_evidence['received_stop']=stop_evidence
        else:
            checks.pop("reset_completed")  # This separate declared workload contains no reset request.
            if args.fault == "source-stall":
                scenario_checks, scenario_evidence = source_fault_oracle(
                    fault, substeps, runtime.profile.raw, result["operator"], period_ns=runtime.period_ns)
            elif args.fault.startswith("transport-"):
                scenario_checks, scenario_evidence = transport_fault_oracle(
                    fault, substeps, runtime.profile.raw, route.health_fault, records, period_ns=runtime.period_ns)
                safety_checks, safety_evidence = substep_safety_oracle(substeps, runtime.profile.raw)
                scenario_checks.update(safety_checks)
                scenario_evidence.update(safety_evidence)
            else:
                scenario_checks, scenario_evidence = worker_fault_oracle(fault, substeps, runtime.profile.raw)
            result["fault_qualification"] = {"checks": scenario_checks,
                "verdict": "Pass" if all(scenario_checks.values()) else "Fail", "evidence": scenario_evidence}
        checks.update(scenario_checks)
        if route is not None and args.motion_policy != "position_target":
            result["original_pose_history"]=history_ingress
            checks["original_pose_history_complete"] = bool(history_ingress["admitted_packets"]>0
                and history_ingress["valid_windows"]==history_ingress["admitted_packets"]
                and history_ingress["invalid_windows"]==0
                and 1<=history_ingress["maximum_samples"]<=POSE_HISTORY_POLICY["maximum_samples"])
        if delivery_before is not None:checks.update(delivery_checks)
        if 'action_route' in result:
            completion_checks,completion_evidence=action_completion_oracle(
                result['action_route']['client'],start,nominal_end_ns)
            checks.update(completion_checks)
            result['action_completion']=completion_evidence
        result["scenario_oracles"] = scenario_evidence
        if args.pattern == "z-ramp" and fault is None:
            binding=None
            if runtime.period_ns==30_000_000:
                from motion_course_oracles import cadence_oracle
                bound_checks,bound_evidence=cadence_oracle(records,course_criteria(runtime.profile.raw,runtime.period_ns),substeps,runtime.model.actuator_ids)
                checks.update({key.replace('course_','lifecycle_',1):value for key,value in bound_checks.items()})
                binding=bool(all(bound_checks.values()) and result['qualification_trace']['drops']==0)
                result['lifecycle_substep_binding']=bound_evidence
            safety_checks,safety_evidence=substep_safety_oracle(substeps,runtime.profile.raw)
            checks.update(safety_checks);result['lifecycle_substep_safety']=safety_evidence
            windows = []
            for label in ("first-grab","second-grab"):
                for side in CHANNELS:
                    acknowledgment = next((a for a in actions if a.get("action") == label
                        and a.get("channel") == side and a.get("accepted")), None)
                    fault_s = schedule["video_freeze"] if label == "second-grab" else schedule["left_loss" if side == "left" else "stop"]
                    windows.append({"name":label+"_"+side,"channel":side,
                        "ack_ns": None if acknowledgment is None else acknowledgment["time_ns"],
                        "fault_ns":start+round(fault_s*1e9)})
            streaming_checks, streaming_evidence = streaming_oracles(records, windows,
                profile=runtime.profile.raw,substep_binding=binding,
                reference_fk=make_reference_fk(runtime.model),
                reference_limits={"velocity":runtime.profile.reference_velocity,
                    "acceleration":runtime.profile.reference_acceleration,"jerk":runtime.profile.reference_jerk})
            checks.update(streaming_checks)
            result["streaming_oracles"] = streaming_evidence
        result.update(checks=checks, verdict="Pass" if all(checks.values()) else "Fail",
                      behavior="Pass" if all(checks.values()) else "Fail", usability="Incomplete")
    except Exception as exception:
        import traceback
        (trial.path / "exception.txt").write_text(traceback.format_exc())
        result.update(verdict="Fail", reason=type(exception).__name__+":"+str(exception))
    finally:
        # Stop both producers before any blocking finalization, including on
        # exceptions. Trace compression must not occupy the receiver owner
        # while the action client is still publishing into its bounded FIFO.
        if operator is not None:
            operator.request_close()
        if wire_actions is not None:
            wire_actions.request_close()
        if affinity is not None:
            result["qualification_affinity"] = affinity.close()
            result.setdefault("checks", {})["qualification_affinity_valid"] = result["qualification_affinity"]["valid"]
            atomic_json(trial.path / "affinity.json", result["qualification_affinity"])
        if fault is not None:
            result["source_pause_cleanup" if isinstance(fault, SourcePause) else "fault_timer_cleanup"] = fault.close()
        if substeps is not None:
            substeps.enabled = False
        gc.callbacks.remove(gc_callback)
        if operator is not None:
            result["operator"] = operator.close()
        if wire_actions is not None:
            result["action_route"] = wire_actions.close()
        if route is not None:
            result["native_route"] = route.close()
            atomic_json(trial.path / "media-timeline.json", list(route.rows))
        if substeps is not None:
            persisted_ns = time.monotonic_ns()
            result["substep_trace"] = substeps.save(trial.path / ("motion-substeps.npz" if course else "lifecycle-substeps.npz" if lifecycle_streaming else "fault-substeps.npz"))
            result["substep_trace_persistence"] = {"started_ns":persisted_ns,
                "finished_ns":time.monotonic_ns(), "phase":"after_source_and_native_close"}
        atomic_json(trial.path / "gc-events.json", {"columns":["monotonic_ns","thread_cpu_ns","thread_id",
            "phase","generation","collected","uncollectable"], "events":list(gc_events),
            "truncated":max(0,gc_event_count-len(gc_events)), "policy":args.owner_heap, "automatic_gc_enabled":gc.isenabled()})
        result["owner_heap"] = heap.close()
    return finish(trial, result, runtime, sink)


def finish(trial, result, runtime, sink):
    result["cleanup"] = runtime.close() if runtime else {}
    result["diagnostics"] = sink.close()
    checks = result.setdefault("checks", {})
    checks["owned_planners_clean_shutdown"] = all(receipt["exit_code"] == 0 and not receipt["forced"]
        for receipt in result["cleanup"].values())
    checks["worker_job_evidence_complete"] = bool(result["cleanup"]) and all(
        receipt.get("archive", {}).get("enabled") is True
        and receipt["archive"].get("complete") is True for receipt in result["cleanup"].values())
    checks["diagnostics_complete"] = result["diagnostics"]["capture_complete"]
    if "native_route" in result:
        native = result["native_route"]
        render, transport = native["render"], native["transport"]
        checks["native_clean_shutdown"] = (render is not None and transport is not None
            and render["exit_code"] == 0 and not render["forced"] and not render["alive"]
            and transport["native_exit_code"] == 0 and not transport["native_forced"]
            and transport["server_exit_code"] == 0 and transport["owned_ports_closed"])
        checks["native_timeline_complete"] = native["counts"]["timeline_drops"] == 0 and native["counts"]["control_event_drops"] == 0
    if "action_route" in result:
        action = result["action_route"]
        client = action["client"]
        checks["action_client_clean_shutdown"] = (not client["alive"] and client["failure"] is None
            and client.get("source_exit_code",0) == 0 and not client.get("source_forced",False))
        if result.get("native_route",{}).get("transport",{}).get("direct_client_acks") is True:
            checks["direct_ack_endpoint_and_client_completion_bound"] = bool(
                client.get("direct_native_ack_receiver") is True
                and result["native_route"]["counts"]["received_acks"] == 0
                and result["native_route"]["transport"]["counters_snapshot"].get("native",{}).get("acks_received",0)>0
                and client.get("parent_counters",{}).get("ack_offer_rejected") == 0)
        checks["action_evidence_complete"] = client["history_truncated"] == 0
        checks["action_offers_complete"] = action["ack_offer_drops"] == 0 and action["input_offer_drops"] == 0
    finalize_latest_handoffs(result, trial.manifest["configuration"])
    if not all(checks.values()):
        result["verdict"] = result["behavior"] = "Fail"
    elif "reason" not in result and "scenario_oracles" in result and result.get("samples",0)>0:
        result["verdict"] = result["behavior"] = "Pass"
    complete_fault_result(result, trial.path, runtime, trial.manifest["configuration"])
    result["acceptance_eligible"] = False
    result["missing"] = ["complete applicable G1 scenario coverage",
                         "actual headset presentation and attended operator for G2"]
    if trial.manifest["configuration"].get("lifecycle") != "wire":
        result["missing"].append("all lifecycle actions through authenticated production protocol")
    if trial.manifest["configuration"].get("media") != "native":
        result["missing"].append("actual rendered/encoded/decoded pixels")
    sealed = trial.seal(json_values(result))
    console = {key: value for key, value in sealed.items() if key not in ("operator", "native_route", "action_route")}
    if "operator" in sealed:
        console["operator"] = {key: value for key, value in sealed["operator"].items() if key != "sample_times_ns"}
        console["operator"]["sample_counts"] = {c: len(v) for c,v in sealed["operator"]["sample_times_ns"].items()}
    if "native_route" in sealed:
        console["native_route_counts"] = sealed["native_route"]["counts"]
    if "action_route" in sealed:
        console["action_route"] = {**sealed["action_route"], "client":{k:v for k,v in sealed["action_route"]["client"].items() if k != "history"}}
    print(json.dumps({"trial": str(trial.path), **console}, indent=2))
    return 0 if sealed["verdict"] == "Pass" else 1


def json_values(value):
    """Preserve owned wire bytes/typed frame identities in cleanup receipts."""
    if is_dataclass(value):
        return json_values(asdict(value))
    if isinstance(value, bytes):
        return {"encoding": "base64", "data": base64.b64encode(value).decode("ascii")}
    if isinstance(value, dict):
        return {key: json_values(child) for key, child in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_values(child) for child in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


if __name__ == "__main__":
    sys.exit(main())
