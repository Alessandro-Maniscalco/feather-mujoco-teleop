#!/usr/bin/env python3
"""Native action/client/dispatcher roundtrip with declared synthetic feedback.

No actuator, physics, rendered-video or actual presentation qualification is
claimed. The separate renderer/native route probes cover pixels. This fixture
isolates control actions and ACK fencing from planner execution timing.
"""
from __future__ import annotations

import argparse
from collections import OrderedDict
from dataclasses import asdict, is_dataclass, replace
import hashlib
import json
from pathlib import Path
import shutil
import sys
import time
from uuid import uuid4

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src"))

from scripted_actions import ActionBootstrap, ScriptedActions
from source_process import ProcessActions
from teleop_v2.actions import ActionDispatcher, SelectionEvidence, WirePresentation, decode_action, encode_ack
from teleop_v2.domain import FrameReference, Observation, PresentedFrame, SourceTime, Supervisor
from teleop_v2.loopback import LoopbackTransport
from teleop_v2.mapping import Pose
from teleop_v2.transport import ClockProof


def json_value(value):
    if is_dataclass(value):return asdict(value)
    if isinstance(value,bytes):return {"hex":value.hex()}
    raise TypeError(type(value).__name__)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",required=True)
    parser.add_argument("--source-process",action="store_true")
    args=parser.parse_args()
    output=Path(args.output).resolve()
    output.mkdir(parents=True,exist_ok=False)
    source_names=["tools/qualify_actions_route.py","tools/scripted_actions.py","tools/source_process.py","tools/scripted_operator.py"]+[
        "src/teleop_v2/"+name+".py" for name in ("actions","domain","mapping","transport","media","loopback","rendering","shared_slot","atomic_queue")]
    hashes={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in source_names}
    for name in source_names:
        destination=output/"source"/name
        destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/name,destination)
    (output/"manifest.json").write_text(json.dumps({"route":"owned native actions/ACKs + production dispatcher + independent scripted client",
        "substitutions":["synthetic fresh zero-position/velocity/effort feedback","virtual exact capture/presentation timestamps","trusted constant-anchor geometry fixture","instant measured-rest fixture; no actuator"],
        "source_sha256":hashes},indent=2)+"\n")
    route=client=None
    records=[];stages=[];checks={};failure=None
    captures=OrderedDict()
    now=time.monotonic_ns()
    supervisor=Supervisor(robot_id="sim",config_hash="synthetic-action-fixture",model_hash="synthetic-static-model",
        source_clock_epoch="local-monotonic",plant_clock_epoch="local-monotonic",resolve_capture=captures.get)
    session="actions-"+uuid4().hex
    assert supervisor.connect("operator",session,now,authenticated=True)
    proof=ClockProof("local-monotonic",0,0,now,now+60_000_000_000,0)
    poses={"left":Pose((.4,-.2,.8),(0.,0.,0.,1.)),"right":Pose((.4,.2,.8),(0.,0.,0.,1.))}
    def select(channel,witness,frame,observation,current):
        if witness.coordinate_frame!="world" or frame.reference not in captures or observation is None:
            return None
        return SelectionEvidence(poses[channel],observation.sequence,frame.reference)
    dispatcher=ActionDispatcher(supervisor,select=select)
    stage="waiting_data";stage_started=time.monotonic();capture_id=observation_sequence=0
    shown=None;next_capture=0;initial_stop=supervisor.stop_generation
    try:
        route=LoopbackTransport(output/"route")
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            now=time.monotonic_ns()
            observation_sequence+=1
            source=SourceTime("local-monotonic",now,now,now+60_000_000_000,now)
            for side in ("left","right"):
                assert supervisor.observe(Observation(side,observation_sequence,(source,)*3,(0.,),(0.,),(0.,)),now)
                assert supervisor.mark_rest(side,observation_sequence,now,braking_reference_complete=True)
            if now>=next_capture:
                capture_id+=1
                ref=FrameReference(session,capture_id,"virtual-action-profile")
                captures[ref]=source
                if len(captures)>120:captures.popitem(last=False)
                shown=PresentedFrame(ref,now,now+1_000_000_000)
                if client is not None:
                    client.set_presentation(WirePresentation(shown.reference,shown.presented_ns,shown.valid_until_ns))
                next_capture=now+33_333_333
            for event in route.poll():
                if event["kind"]=="ready" and client is None:
                    stamp=replace(supervisor.stamp("left"),grab_generation=0)
                    bootstrap=ActionBootstrap("sim","operator","simulator","local-monotonic",stamp,
                        tuple(supervisor.channels[c].generation for c in ("left","right")))
                    client=(ProcessActions(bootstrap,route.action_sender()) if args.source_process
                            else ScriptedActions(bootstrap,route.offer_action))
                    client.set_presentation(WirePresentation(shown.reference,shown.presented_ns,shown.valid_until_ns))
                    for side in ("left","right"):client.set_state("tracking",side,True)
                    for kind in ("focus","neutral"):client.set_state(kind,"global",True)
                    stage="calibration_ready"
                elif event["kind"]=="action":
                    action=decode_action(event["data"])
                    received=time.monotonic_ns()
                    ack=dispatcher.dispatch_parsed(event["parsed_action"],received,authenticated_participant=event["participant_id"],proof=proof)
                    records.append({"action_id":action.action_id,"kind":action.action_type,"channel":action.channel,
                        "source_ns":action.source_time_ns,"received_ns":received,"sequence":action.sequence,
                        "wire_hex":event["data"].hex(),"wire_sha256":hashlib.sha256(event["data"]).hexdigest(),
                        "ack":None if ack is None else asdict(ack)})
                    if ack is not None and not route.offer_dispatch_ack(ack):
                        raise RuntimeError("ack_offer_capacity")
                elif event["kind"]=="ack" and client is not None:
                    if not client.offer_ack(event):raise RuntimeError("client_ack_capacity")
                elif event["kind"]=="error":raise RuntimeError("native_error:"+event["reason"])
            now=time.monotonic_ns()
            dispatcher.tick(now)
            if client is None:
                time.sleep(.005);continue
            if client.failure:raise RuntimeError(client.failure)
            snapshot=client.snapshot
            previous=stage
            if stage=="calibration_ready" and snapshot.reset_inputs_ready(now) and snapshot.presentation_ready(now):
                checks["native_presentation_acknowledged"] = supervisor.presentation is not None
                assert client.request_calibrate()
                stage="calibration_ack"
            elif stage=="calibration_ack" and snapshot.stamp.calibration_revision>0:
                for side in ("left","right"):assert client.set_state("grip",side,True)
                stage="grip_ack"
            elif stage=="grip_ack" and all(snapshot.state("grip",side) and snapshot.state("grip",side).pressed for side in ("left","right")):
                for side in ("left","right"):
                    assert client.request_grab(side,WirePresentation(shown.reference,shown.presented_ns,shown.valid_until_ns),(0.,0.,0.),(1.,0.,0.))
                stage="grab_ack"
            elif stage=="grab_ack" and all(snapshot.authority(side,now) is not None for side in ("left","right")):
                checks["both_accepted_server_anchors"]=all(snapshot.authority(side,now).anchor==poses[side] for side in ("left","right"))
                assert client.set_state("grip","left",False)
                stage="left_release"
            elif stage=="left_release" and time.monotonic()-stage_started>.15:
                checks["release_is_independent"]=not supervisor.channels["left"].grabbed and supervisor.channels["right"].grabbed and snapshot.authority("right",now) is not None
                assert client.request_stop()
                stage="stop_ack"
            elif stage=="stop_ack" and snapshot.stamp.stop_generation>initial_stop:
                checks["stop_accepted_and_acquisitions_retired"]=supervisor.stop_latched and not snapshot.acquisitions
                assert client.set_state("grip","right",False)
                assert client.set_state("b","global",False)
                stage="reset_ready"
            elif stage=="reset_ready" and snapshot.reset_inputs_ready(now) and time.monotonic()-stage_started>.15:
                assert client.set_state("b","global",True)
                stage="reset_hold"
            elif stage=="reset_hold" and time.monotonic()-stage_started>2.15:
                assert client.set_state("b","global",False)
                stage="reset_ack"
            elif stage=="reset_ack" and snapshot.last_reset_serial is not None:
                checks["reset_acknowledged_without_reacquisition"]=not supervisor.stop_latched and not snapshot.acquisitions and not any(c.grabbed for c in supervisor.channels.values())
                stage="complete"
            if stage!=previous:
                stage_started=time.monotonic()
                stages.append({"stage":stage,"at_ns":time.monotonic_ns()})
            if stage=="complete":break
            time.sleep(.005)
        checks["completed_finite_protocol_scenario"]=stage=="complete"
        checks["no_motion_authority_fixture"]=all(c.latest is None for c in supervisor.channels.values())
    except BaseException as error:
        failure=type(error).__name__+":"+str(error)
    finally:
        client_receipt=None if client is None else client.close()
        route_receipt=None if route is None else route.close()
    checks["client_closed_cleanly"]=client_receipt is not None and not client_receipt["alive"] and client_receipt["failure"] is None
    checks["native_closed_cleanly"]=route_receipt is not None and route_receipt["native_exit_code"]==0 and not route_receipt["native_forced"] and route_receipt["server_exit_code"]==0 and route_receipt["owned_ports_closed"]
    checks["exact_source_unchanged"]=hashes=={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in source_names}
    result={"verdict":"Pass" if all(checks.values()) and failure is None else "Fail","checks":checks,"failure":failure,
        "scope":"native action/ACK admission only; synthetic feedback/selection/rest/presentation, no actuator proof",
        "source_process":args.source_process,
        "stages":stages,"client":client_receipt,"transport":route_receipt}
    (output/"records.json").write_text(json.dumps(records,indent=2)+"\n")
    (output/"result.json").write_text(json.dumps(result,indent=2,default=json_value)+"\n")
    print(json.dumps({"verdict":result["verdict"],"checks":checks,"failure":failure,"actions":len(records)}))
    return 0 if result["verdict"]=="Pass" else 1


if __name__=="__main__":raise SystemExit(main())
