"""Small independent numeric/motion summary of the functional JSONL record."""
from pathlib import Path
import argparse,json
import numpy as np

def read(directory):
    directory=Path(directory);result=json.loads((directory/"result.json").read_text())
    rows=[json.loads(line) for line in (directory/"measurements.jsonl").read_text().splitlines()]
    commands=[json.loads(line) for line in (directory/"commands.jsonl").read_text().splitlines()]
    q=np.array([r["q"] for r in rows]);v=np.array([r["v"] for r in rows]);a=np.array([r["a"] for r in rows])
    rq=np.array([r["reference_q"] for r in rows]);rv=np.array([r["reference_v"] for r in rows]);ra=np.array([r["reference_a"] for r in rows])
    times=np.array([r["sample_ns"] for r in rows],dtype=np.int64);sim=np.array([r["simulation_s"] for r in rows])
    report=dict(schema="minimal-independent-record-summary-v1",qualification="NOT_G1_NOT_HARDWARE_SAFE",rows=len(rows),checks={})
    checks=report["checks"]
    checks["original_advancing_samples"]=bool(np.all(np.diff(times)>0) and np.max(abs(np.diff(sim)-.002))<1e-10 and all(b["revision"]==a["revision"]+1 for a,b in zip(rows,rows[1:])))
    checks["all_measured_guards_accepted"]=all(r["accepted"] and not r["reasons"] for r in rows)
    checks["finite_measured_and_reference"]=bool(np.isfinite(np.concatenate((q,v,a,rq,rv,ra))).all())
    checks["arm_reference_limits"]=bool(np.max(abs(rv[:,:14]))<=.7+1e-8 and np.max(abs(ra[:,:14]))<=4+1e-8 and np.max(abs(np.diff(ra[:,:14],axis=0))/.002)<=160+1e-7)
    effort=np.array([r["effort"] for r in rows])
    checks["arm_effort_100Nm"]=bool(np.max(abs(effort[:,:14]))<=100.+1e-8)
    report["max_arm_effort_nm"]=float(np.max(abs(effort[:,:14])))
    checks["arm_measured_limits"]=bool(np.max(abs(v[:,:14]))<=1.2+1e-8 and np.max(abs(a[:,:14]))<=12+1e-8 and np.max(abs(np.diff(a[:,:14],axis=0))/.002)<=480+1e-7 and np.max(abs(q[:,:14]-rq[:,:14]))<=.002+1e-8)
    motion={}
    for side in ("left","right"):
        intents=[r["intent"] for r in commands if r["kind"]=="intent" and r["intent"]["channel"]==side]
        wanted=np.array([r["goal"]["position"] for r in intents]);actual=np.array([r["wrist_base"][side] for r in rows])
        span=float(max(np.linalg.norm(wanted-wanted[0],axis=1)));measured=float(max(np.linalg.norm(actual-actual[0],axis=1)))
        speed=np.linalg.norm(np.diff(actual,axis=0),axis=1)/.002
        motion[side]=dict(commanded_excursion_m=span,measured_excursion_m=measured,ratio=measured/span,
            peak_tcp_speed_m_s=float(max(speed)),simulation_s_above_0p1=float(np.sum(speed>.1)*.002))
        checks[side+"_useful_motion"]=span>=.25 and measured>=.25 and measured>=.8*span and float(max(speed))>=.15 and np.sum(speed>.1)*.002>1.
    report["motion"]=motion
    stops=[]
    for r in commands:
        if r["kind"]!="action" or not r["ack"] or not r["ack"]["accepted"]:continue
        wire=json.loads(bytes.fromhex(r["raw_hex"]))
        if wire["action_type"]=="b" and wire["payload"]["pressed"]:stops.append(r["ack"]["ack_time_ns"])
    if stops:
        stop=stops[0];index=max(0,int(np.searchsorted(times,stop))-1)
        report["moving_stop"]=dict(received_ns=stop,first_recorded_response_s=float((times[index+1]-stop)/1e9),
            arm_velocity_before_stop=float(np.max(abs(v[index,:14]))),
            max_arm_travel_rad=float(np.max(abs(q[index:,:14]-q[index,:14]))),confirmed_rest_wall_s=result.get("stop_rest_s"))
        checks["moving_arm_stop_exercised"]=report["moving_stop"]["arm_velocity_before_stop"]>.01
        arm_rest={}
        for side,ix in (("left",slice(0,7)),("right",slice(7,14))):
            since=None;confirmed=None
            for i in range(index+1,len(rows)):
                quiet=(np.max(abs(v[i,ix]))<=.002 and np.max(abs(a[i,ix]))<=.20 and np.max(abs(rv[i,ix]))<1e-14 and np.max(abs(ra[i,ix]))<1e-14)
                if not quiet:since=None;continue
                if since is None:since=i
                if times[i]-times[since]>=100_000_000 and sim[i]-sim[since]>=.1-1e-10:
                    confirmed=float((times[i]-stop)/1e9);break
            arm_rest[side]=confirmed
            checks[side+"_arm_confirmed_rest_within0p8s"]=confirmed is not None and confirmed<=.8
        report["moving_stop"]["confirmed_arm_rest_wall_s"]=arm_rest
        checks["arm_stop_travel"]=report["moving_stop"]["max_arm_travel_rad"]<=.10
        checks["stop_response_recorded_within65ms"]=report["moving_stop"]["first_recorded_response_s"]<=.065
    else:checks["moving_arm_stop_exercised"]=False
    report["checks"]={name:bool(value) for name,value in checks.items()}
    report["diagnostic_checks_pass"]=all(report["checks"].values())
    report["limits_of_evidence"]="Synthetic input/presentation fixture; no optical/display, collision certificate, universal stopping proof, cloud/hardware or formal timing claim. Stop response is a recorded measurement boundary, not independent optical/hardware reaction."
    return report

if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("directory",type=Path);parser.add_argument("--output",default="independent-summary.json");args=parser.parse_args()
    report=read(args.directory);target=args.directory/args.output
    if target.exists():raise FileExistsError(target)
    target.write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report,indent=2));raise SystemExit(0 if report["diagnostic_checks_pass"] else 1)
