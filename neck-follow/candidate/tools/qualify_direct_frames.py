#!/usr/bin/env python3
"""Owned actual MuJoCo hold -> direct renderer/native H264 probe.

This proves frame identity, bounded owner IPC and progress around owned stalls.
It does not qualify actuator pursuit, braking from motion, or a headset display.
"""
from dataclasses import asdict, is_dataclass, replace
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import sys
import time
from types import SimpleNamespace
from uuid import uuid4

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src"))
from native_route import NativeRoute
from scripted_actions import ActionBootstrap
from source_process import ProcessActions
from teleop_v2.actions import ActionDispatcher, WirePresentation
from teleop_v2.domain import Observation, SourceTime, Supervisor
from teleop_v2.media import CaptureRegistry
from teleop_v2.model import RobotModel
from teleop_v2.plant import MujocoPlant
from teleop_v2.rendering import FRAME_HANDOFF_HASH
from teleop_v2.transport import ClockProof


def json_value(value):
    if is_dataclass(value):return asdict(value)
    if isinstance(value,bytes):return {"hex":value.hex()}
    raise TypeError(type(value).__name__)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",required=True)
    args=parser.parse_args()
    output=Path(args.output).resolve();output.mkdir(parents=True,exist_ok=False)
    names=[str(p.relative_to(ROOT)) for folder in ("src/teleop_v2","tools") for p in (ROOT/folder).glob("*.py")]
    hashes={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in names}
    for name in names:
        destination=output/"source"/name;destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/name,destination)
    (output/"manifest.json").write_text(json.dumps({"source_sha256":hashes,
        "scope":"actual MuJoCo measured hold snapshots; direct EGL/H264/decoder; virtual presentation only",
        "frame_handoff_hash":FRAME_HANDOFF_HASH},indent=2)+"\n")
    route=client=None;checks={};failure=None;closed={};records=[];decode_rows=[];stalls=[]
    counters={};native_stopped=False;steady=None;calibration_requested=False;sequence=0
    model=RobotModel();plant=MujocoPlant(model);hold=plant.observe().arm_position
    registry=CaptureRegistry();now=time.monotonic_ns()
    supervisor=Supervisor(robot_id="sim",config_hash="direct-frame-fixture",model_hash=model.identity,
        source_clock_epoch="local-monotonic",plant_clock_epoch="local-monotonic",resolve_capture=registry.resolve)
    assert supervisor.connect("operator","direct-"+uuid4().hex,now,authenticated=True)
    proof=ClockProof("local-monotonic",0,0,now,now+60_000_000_000,0)
    faults=[]
    def fault(reason,at_ns,details=None):
        faults.append({"reason":reason,"at_ns":at_ns,"details":details})
        supervisor.set_health(at_ns,healthy=False)
    runtime=SimpleNamespace(model=model,registry=registry,supervisor=supervisor,
        last_observation=plant.observe(),external_fault=fault)
    dispatcher=ActionDispatcher(supervisor,select=lambda *args:None)
    try:
        route=NativeRoute(runtime,output/"route")
        bootstrap=ActionBootstrap("sim","operator","simulator","local-monotonic",
            replace(supervisor.stamp("left"),grab_generation=0),(0,0))
        client=ProcessActions(bootstrap,route.transport.action_sender())
        for side in ("left","right"):client.set_state("tracking",side,True)
        for kind in ("focus","neutral"):client.set_state(kind,"global",True)
        start=time.monotonic_ns();deadline=start+15_000_000_000;next_step=start
        render_active=False;render_done=False;native_done=False
        while time.monotonic_ns()<deadline:
            time.sleep(max(0,(next_step-time.monotonic_ns())/1e9));next_step+=10_000_000
            runtime.last_observation=plant.step(hold,steps=5)
            observation=runtime.last_observation;now=observation.sample_ns;sequence+=1
            source=SourceTime("local-monotonic",now,now,now+60_000_000_000,now)
            for index,side in enumerate(("left","right")):
                sl=slice(index*7,(index+1)*7)
                assert supervisor.observe(Observation(side,sequence,(source,)*3,
                    tuple(observation.arm_position[sl]),tuple(observation.arm_velocity[sl]),tuple(observation.arm_effort[sl])),now)
            began=time.monotonic_ns();_,decoded=route.poll(time.monotonic_ns());poll_ns=time.monotonic_ns()-began
            for event in decoded:
                capture=registry.capture(event["reference"])
                assert capture is not None and capture.source.original==event["capture_ns"]
                shown=WirePresentation(event["reference"],time.monotonic_ns(),time.monotonic_ns()+150_000_000)
                client.set_presentation(shown)
                decode_rows.append({**event,"virtual_presented_ns":shown.presented_ns,
                    "capture":asdict(capture)})
            for event in route.take_control_events():
                if event["kind"]=="action":
                    route.sync_revision()
                    ack=dispatcher.dispatch_parsed(event["parsed_action"],time.monotonic_ns(),
                        authenticated_participant=event["participant_id"],proof=proof)
                    if ack is not None:route.transport.offer_dispatch_ack(ack)
                elif event["kind"]=="ack":client.offer_ack(event)
            dispatcher.tick(time.monotonic_ns())
            snap=client.snapshot
            if steady is None and route.ready and decode_rows and snap.presentation_ready(time.monotonic_ns()):
                steady=time.monotonic_ns()
                counters["ready"]={"source":client.counters_snapshot(),"native":route.transport.counters_snapshot()}
            elapsed=None if steady is None else (time.monotonic_ns()-steady)/1e9
            if elapsed is not None:
                if elapsed>=.3 and not calibration_requested:
                    assert client.request_calibrate();calibration_requested=True
                if elapsed>=.8 and not render_active and not render_done:
                    route.render.stall_event.set();render_active=True
                    stalls.append({"kind":"render_stall_start","at_ns":time.monotonic_ns(),"sequence":sequence})
                if elapsed>=.95 and render_active:
                    route.render.stall_event.clear();render_active=False;render_done=True
                    stalls.append({"kind":"render_stall_end","at_ns":time.monotonic_ns(),"sequence":sequence})
                if elapsed>=1.8 and not native_stopped and not native_done:
                    os.kill(route.transport.process.pid,signal.SIGSTOP);native_stopped=True
                    stalls.append({"kind":"native_stall_start","at_ns":time.monotonic_ns(),"sequence":sequence})
                if elapsed>=1.92 and native_stopped:
                    os.kill(route.transport.process.pid,signal.SIGCONT);native_stopped=False;native_done=True
                    stalls.append({"kind":"native_stall_end","at_ns":time.monotonic_ns(),"sequence":sequence})
            records.append({"at_ns":time.monotonic_ns(),"simulation_time_s":observation.simulation_time_s,
                "sequence":sequence,"route_poll_ns":poll_ns,"decoded":len(decoded),"steady_elapsed_s":elapsed})
            if route.health_fault or client.failure:raise RuntimeError(str(route.health_fault or client.failure))
            if elapsed is not None and elapsed>=3.3:break
        counters["end"]={"source":client.counters_snapshot(),"native":route.transport.counters_snapshot()}
        checks["steady_reached"]=steady is not None
        checks["all_stalls_completed"]=len(stalls)==4
        checks["parent_advances_actual_physics_during_stalls"]=len(stalls)==4 and all(
            end["sequence"]-begin["sequence"]>=4 for begin,end in zip(stalls[::2],stalls[1::2]))
        checks["exact_frames_resume_after_each_stall"]=len(stalls)==4 and all(any(
            row["decode_ns"]>end["at_ns"] and row["capture_ns"]>end["at_ns"] for row in decode_rows) for end in stalls[1::2])
        checks["capture_revision_crossed_native_action"]=supervisor.calibration_revision==1 and len({r["reference"].epoch for r in decode_rows})==2
        checks["no_capture_wrist_mismatch"]=all(row["wrist_snapshot_max_error_m"]<1e-10 for row in route.rows if row["kind"]=="rendered")
        checks["direct_owner_poll_bounded_100ms"]=bool(records) and max(row["route_poll_ns"] for row in records)<100_000_000
        checks["no_source_send_before_native_ready"]=counters["ready"]["source"]["child"]["send_offer_rejected"]==0
        checks["no_motion_authority_requested"]=not any(c.grabbed or c.latest is not None for c in supervisor.channels.values())
        checks["health_remains_available"]=not faults
    except BaseException as error:
        failure=type(error).__name__+":"+str(error)
    finally:
        if native_stopped:os.kill(route.transport.process.pid,signal.SIGCONT)
        if route is not None:route.render.stall_event.clear()
        if client is not None:closed["source"]=client.close()
        if route is not None:closed["route"]=route.close()
    if closed:
        source=closed.get("source",{});owned=closed.get("route",{});native=owned.get("transport",{});render=owned.get("render",{})
        checks["owned_cleanup"]=source.get("source_exit_code")==0 and not source.get("source_forced",True) and native.get("native_exit_code")==0 and not native.get("native_forced",True) and native.get("owned_ports_closed",False) and render.get("exit_code")==0 and not render.get("forced",True)
    checks["exact_source_unchanged"]=hashes=={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in names}
    result={"verdict":"Pass" if checks and all(checks.values()) and failure is None else "Fail",
        "failure":failure,"checks":checks,"counters":counters,"cleanup":closed,"stalls":stalls,
        "scope":"MuJoCo hold only; decode and scripted virtual presentation are distinct; native SIGSTOP can cause explicitly counted capacity losses"}
    (output/"result.json").write_text(json.dumps(result,indent=2,default=json_value)+"\n")
    (output/"observations.json").write_text(json.dumps(records,indent=2)+"\n")
    (output/"decoded.json").write_text(json.dumps(decode_rows,indent=2,default=json_value)+"\n")
    if route is not None:(output/"timeline.json").write_text(json.dumps(list(route.rows),indent=2,default=json_value)+"\n")
    print(json.dumps({"verdict":result["verdict"],"checks":checks,"failure":failure,"decoded":len(decode_rows)}))
    return 0 if result["verdict"]=="Pass" else 1


if __name__=="__main__":raise SystemExit(main())
