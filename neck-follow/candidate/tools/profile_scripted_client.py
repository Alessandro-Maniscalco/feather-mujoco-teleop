#!/usr/bin/env python3
"""Matched source-process experiment; no native service, plant or authority.

The owner workload is explicitly synthetic (4 ms Python CPU at 100 Hz).
Client work uses production sampling/codecs plus a declared synthetic ACK echo.
The echo's encoder CPU is reported separately because production encodes ACKs
in the executor. This experiment attributes GIL interference, not runtime safety.
"""
from __future__ import annotations
import argparse
import cProfile
from dataclasses import replace
import hashlib
import io
import json
import multiprocessing as mp
from pathlib import Path
import pstats
import queue
import shutil
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from scripted_actions import ActionBootstrap, ScriptedActions
from teleop_v2.actions import WireAck, WirePresentation, decode_action, decode_ack, encode_action, encode_ack
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.domain import FrameReference
from teleop_v2.shared_slot import LatestSharedSlot, SharedFlag


def stats(values):
    ordered = sorted(values)
    return {"n":len(ordered),"p50_ns":ordered[len(ordered)//2],
            "p99_ns":ordered[min(len(ordered)-1,int(len(ordered)*.99))],"max_ns":ordered[-1]}


def client_work(bootstrap, stop, ready, result):
    out, samples, encode_times, send_times = [], [], [], []
    transport = AtomicPipeQueue(32)
    def send(raw):
        start = time.thread_time_ns()
        value = decode_action(raw)  # Parent offer_action validation.
        transport._freeze(raw)  # Exact atomic immutable-size serialization.
        out.append(value)
        send_times.append(time.thread_time_ns()-start)
        return True
    client = ScriptedActions(bootstrap, send, autostart=False)
    for side in ("left","right"):
        client.set_state("tracking",side,True)
    for kind in ("focus","neutral"):
        client.set_state(kind,"global",True)
    deadline = time.monotonic_ns()
    ready.set()
    started_cpu = time.thread_time_ns()
    index = 0
    try:
        while not stop.is_set():
            time.sleep(max(0.,(deadline-time.monotonic_ns())/1e9))
            now = time.monotonic_ns()
            index += 1
            client.set_presentation(WirePresentation(FrameReference("synthetic",index,"profile"),now,now+1_000_000_000))
            start_wall, start_cpu = time.monotonic_ns(), time.thread_time_ns()
            client.sample(now)
            samples.append((now, time.monotonic_ns()-start_wall,time.thread_time_ns()-start_cpu))
            # Declared synthetic echo; not an ActionDispatcher or native route.
            start = time.thread_time_ns()
            for action in out:
                ack = WireAck(action.action_type,action.action_id,action.sequence,action.robot_id,
                    action.participant_id,action.channel,True,"synthetic_echo",time.monotonic_ns(),
                    action.stamp,bootstrap.grab_generations)
                client.offer_ack({"kind":"ack","participant_id":"simulator","data":encode_ack(ack)})
            out.clear()
            encode_times.append(time.thread_time_ns()-start)
            deadline += 16_666_667
            if now-deadline>16_666_667: deadline=now+16_666_667
        receipt = client.close()
        result.put_nowait({"sample_cpu":stats([x[2] for x in samples]),"sample_wall":stats([x[1] for x in samples]),
            "sample_gaps":stats([b[0]-a[0] for a,b in zip(samples,samples[1:])]),
            "synthetic_ack_encode_cpu":stats(encode_times),"parent_send_validation_cpu":stats(send_times),
            "source_thread_cpu_total_ns":time.thread_time_ns()-started_cpu,
            "sent":receipt["snapshot"].sent,"accepted_acks":receipt["snapshot"].accepted_acks,
            "sample_times_ns":[x[0] for x in samples],"failure":receipt["failure"]})
    finally:
        transport.close()


def owner_trial(mode, bootstrap, seconds):
    stop, ready, result = SharedFlag(), SharedFlag(), LatestSharedSlot(262_144)
    worker = None
    if mode != "baseline":
        factory = threading.Thread if mode=="thread" else mp.get_context("spawn").Process
        worker = factory(target=client_work,args=(bootstrap,stop,ready,result),daemon=True)
        worker.start()
        deadline=time.monotonic()+5
        while not ready.is_set():
            if time.monotonic()>deadline:raise TimeoutError("client bootstrap")
            time.sleep(.005)
    rows=[]
    end=time.monotonic()+seconds
    deadline=time.monotonic_ns()
    value=1
    while time.monotonic()<end:
        time.sleep(max(0.,(deadline-time.monotonic_ns())/1e9))
        wall,cpu=time.monotonic_ns(),time.thread_time_ns()
        # Explicit fixed thread-CPU demand, not an executor implementation.
        while time.thread_time_ns()-cpu<4_000_000:
            value=(value*1664525+1013904223)&0xffffffff
        finish=time.monotonic_ns()
        rows.append((wall-deadline,finish-wall,time.thread_time_ns()-cpu))
        deadline+=10_000_000
    stop.set()
    receipt=None
    if worker:
        worker.join(2)
        if worker.is_alive():raise RuntimeError("source did not stop")
        receipt=result.get_nowait()
    result.close()
    return {"mode":mode,"owner_lateness":stats([x[0] for x in rows]),
        "owner_work_wall":stats([x[1] for x in rows]),"owner_work_cpu":stats([x[2] for x in rows]),
        "owner_elapsed_over_10ms":sum(x[0]+x[1]>=10_000_000 for x in rows),"source":receipt,
        "owner_rows":rows,"synthetic_checksum":value}


def microprofile(rows, output):
    actions=[bytes.fromhex(row["data_hex"]) for row in rows if row["kind"]=="action"]
    acks=[bytes.fromhex(row["data_hex"]) for row in rows if row["kind"]=="ack"]
    parsed_actions=[decode_action(x) for x in actions]
    parsed_acks=[decode_ack(x) for x in acks]
    transport=AtomicPipeQueue(32)
    result={}
    for name,operation,values in (("decode_action",decode_action,actions),("decode_ack",decode_ack,acks),
            ("encode_action_self_validates",encode_action,parsed_actions),("encode_ack_self_validates",encode_ack,parsed_acks),
            ("atomic_freeze_action",transport._freeze,actions),("raw_action_hex_receipt",bytes.hex,actions)):
        times=[]
        for value in values:
            start=time.thread_time_ns();operation(value);times.append(time.thread_time_ns()-start)
        result[name]=stats(times)
    profiler=cProfile.Profile()
    profiler.enable()
    for value in parsed_actions:encode_action(value)
    for value in parsed_acks:encode_ack(value)
    profiler.disable()
    text=io.StringIO();pstats.Stats(profiler,stream=text).sort_stats("cumulative").print_stats(35)
    (output/"codec-cprofile.txt").write_text(text.getvalue())
    transport.close()
    return result


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--input",required=True)
    parser.add_argument("--output",required=True)
    parser.add_argument("--seconds",type=float,default=2.5)
    args=parser.parse_args()
    output=Path(args.output);output.mkdir(parents=True,exist_ok=False)
    sources=["tools/profile_scripted_client.py","tools/scripted_actions.py","src/teleop_v2/actions.py",
             "src/teleop_v2/transport.py","src/teleop_v2/atomic_queue.py","src/teleop_v2/shared_slot.py"]
    hashes={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources}
    for name in sources:
        destination=output/"source"/name;destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/name,destination)
    rows=json.loads(Path(args.input).read_text())
    first=next(decode_action(bytes.fromhex(r["data_hex"])) for r in rows if r["kind"]=="action")
    bootstrap=ActionBootstrap(first.robot_id,first.participant_id,"simulator","local-monotonic",
        replace(first.stamp,grab_generation=0),(first.stamp.grab_generation,)*2)
    results=[]
    for mode in ("baseline","thread","process","process","thread","baseline"):
        result=owner_trial(mode,bootstrap,args.seconds);results.append(result)
        print(json.dumps({"mode":mode,"owner_lateness":result["owner_lateness"],
            "owner_work_wall":result["owner_work_wall"]}),flush=True)
    result={"scope":__doc__,"input_sha256":hashlib.sha256(Path(args.input).read_bytes()).hexdigest(),
            "microprofile":microprofile(rows,output),"trials":results,"source_sha256":hashes,
            "sources_unchanged":hashes=={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources}}
    (output/"result.json").write_text(json.dumps(result,indent=2)+"\n")
    return 0


if __name__=="__main__":raise SystemExit(main())
