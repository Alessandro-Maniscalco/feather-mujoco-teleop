"""Reproducible synthetic controller/presentation fixture with actual MuJoCo."""
from dataclasses import asdict,is_dataclass,replace
from pathlib import Path
import argparse,json,math,time,sys,traceback,hashlib,platform
import numpy as np
from runtime import MinimalRuntime,configuration
from pacing import CyclePacer,BoundedRecords,GCAudit
from teleop_v2.actions import WireAction,WirePresentation,DirectSelectionWitness,SelectionEvidence,encode_action
from teleop_v2.domain import FrameReference,PresentedFrame,SourceTime,Intent
from teleop_v2.body_inputs import BodyControls
from teleop_v2.mapping import Pose,GrabMapping,matrix_quaternion,quaternion_matrix
from teleop_v2.transport import ClockProof

class Fixture:
    """Declared local source clock and synthetic presentation, never actual RGB."""
    def __init__(self,runtime):
        self.rt=runtime; self.s=runtime.supervisor; self.records={}; self.frames=0; self.seq={}; self.states={}
        now=time.monotonic_ns()
        assert self.s.connect("operator","minimal-session",now,authenticated=True)
        self.s.resolve_capture=self.records.get
        self.dispatch=runtime.dispatcher(self.select)
        self.proof=ClockProof("xr",0,0,now,now+120_000_000_000,0)
        self.command_rows=BoundedRecords(max_records=20000,max_bytes=64*1024**2); self.mappings={}
        self.refresh()
    def select(self,side,witness,frame,observed,now):
        if not isinstance(witness,DirectSelectionWitness) or frame.reference not in self.records:return None
        position,rotation=self.rt.last_observation.wrists[side]
        if np.linalg.norm(np.asarray(witness.point_world)-position)>.06:return None
        pose=self.rt.model.wrist_poses(self.rt.last_observation.qpos)[side]
        return SelectionEvidence(Pose(tuple(pose.translation),matrix_quaternion(pose.rotation)),observed.sequence,frame.reference)
    def refresh(self):
        now=time.monotonic_ns();self.frames+=1
        self.ref=FrameReference("synthetic-presentation",self.frames,"explicit-no-pixels-fixture")
        self.records[self.ref]=SourceTime("local-monotonic",now,now,now+1_000_000_000)
        while len(self.records)>120:self.records.pop(next(iter(self.records)))
        self.frame=PresentedFrame(self.ref,now,now+500_000_000)
        assert self.s.present(self.frame,"operator",self.s.session_epoch,now)
    def action(self,kind,channel="global",**kwargs):
        now=time.monotonic_ns(); stream=("grip" if kind=="release" else kind,channel)
        self.seq[stream]=self.seq.get(stream,0)+1
        stamp=self.s.stamp(channel) if channel in self.s.channels else replace(self.s.stamp("left"),grab_generation=0)
        action=WireAction(kind,f"minimal-{kind}-{channel}-{self.seq[stream]}","sim","operator",channel,stamp,self.seq[stream],now,"xr",**kwargs)
        ack=self.dispatch.dispatch(encode_action(action),time.monotonic_ns(),authenticated_participant="operator",proof=self.proof)
        self.command_rows.append(dict(kind="action",raw_hex=encode_action(action).hex(),ack=None if ack is None else asdict(ack)))
        return ack
    def state(self,kind,pressed,channel="global"):
        stream=("grip" if kind=="release" else kind,channel);old=self.states.get(stream)
        edge=0 if old is None else old[1]+int(old[0]!=pressed)
        edge_ns=time.monotonic_ns() if old is None or old[0]!=pressed else old[2]
        self.states[stream]=(pressed,edge,edge_ns)
        return self.action(kind,channel,pressed=pressed,edge_generation=edge,edge_source_ns=edge_ns)
    def health(self,neutral=True):
        self.refresh()
        for kind,channel,value in (("focus","global",True),("tracking","left",True),("tracking","right",True),("neutral","global",neutral)):
            ack=self.state(kind,value,channel)
            assert ack and ack.accepted,(kind,ack)
        for side in ("left","right"):
            pressed=self.states.get(("grip",side),(False,))[0]
            assert self.state("grip" if pressed else "release",pressed,side).accepted
    def acquire(self):
        for side in ("left","right"):
            assert self.state("grip",True,side).accepted
            grip=self.states[("grip",side)];point=self.rt.last_observation.wrists[side][0]
            ack=self.action("begin_grab",side,presented_frame=self.shown(),selection=DirectSelectionWitness(grip[1],grip[2],tuple(point)))
            assert ack.accepted,ack
            controller=Pose(ack.anchor.position,ack.anchor.orientation)
            self.mappings[side]=GrabMapping(ack.anchor,controller,tuple(map(tuple,np.eye(3))))
    def shown(self):return WirePresentation(self.ref,self.frame.presented_ns,self.frame.valid_until_ns)
    def arm(self,side,goal):
        mapping=self.mappings[side]
        # A robot-base fixture controller; existing Quest XR frame code is unchanged.
        anchor=mapping.anchor; c0=mapping.controller_anchor
        controller=Pose(tuple(np.asarray(c0.position)+(np.asarray(goal.position)-anchor.position)/2),goal.orientation)
        mapped=mapping.goal(controller);now=time.monotonic_ns()
        key=("intent",side);self.seq[key]=self.seq.get(key,0)+1
        source=self.proof.map(now,now)
        intent=Intent(side,"operator",self.s.stamp(side),self.seq[key],source,mapped,self.frame,"sim")
        accepted=self.s.submit_intent(intent,now)
        assert accepted,(side, self.s.events[-1] if self.s.events else None)
        self.command_rows.append(dict(kind="intent",intent=asdict(intent),controller=asdict(controller)))


def arm_posture(q0,t):
    """Base-frame goal family with elbow reserve before torso motion at 3 s."""
    phase=.5-.5*math.cos(2*math.pi*t/10.)
    bend=.65*(.5-.5*math.cos(math.pi*min(max(t,0.)/2.,1.)))
    desired=q0.copy()
    desired[:7]+=phase*np.array([.45,.12,0.,-.35,0.,.06,0.])
    desired[7:14]+=phase*np.array([-.45,-.12,0.,.35,0.,-.06,0.])
    desired[3]-=bend; desired[10]+=bend
    return desired


def course_arm_time(t,seconds):
    """Keep the <=16s fixture; accelerate phase smoothly for a moving32s Stop.

    The original32s Stop at30s hit a sinusoid endpoint. A smooth2.5s phase
    advance after16s places it at32.5s in the same feasible posture family.
    """
    if seconds<=16:return t
    blend=min(max((t-16.)/10.,0.),1.)
    return t+2.5*(.5-.5*math.cos(math.pi*blend))


def main(candidate=None):
    parser=argparse.ArgumentParser();parser.add_argument("--seconds",type=float,default=6.)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--include-turn",action="store_true",help="Include the9-12s turn segment; use --seconds 16 or longer")
    args=parser.parse_args()
    if not 2<args.seconds<=32:parser.error("seconds must be >2 and <=32")
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    task=Path(__file__).resolve().parent.parent
    candidate=Path(candidate or task/"candidate").resolve()
    pins={str(p.relative_to(task/"minimal")):hashlib.sha256(p.read_bytes()).hexdigest() for p in (task/"minimal").iterdir() if p.suffix in (".py",".json")}
    rt=MinimalRuntime(configuration(candidate)); fixture=Fixture(rt)
    provenance=dict(minimal_files_sha256=pins,candidate=str(candidate),configuration=rt.configuration.identity,
        model=rt.model.identity,typed_profiles=dict(rt.configuration.files),python=sys.version,platform=platform.platform())
    (out/"provenance.json").write_text(json.dumps(provenance,indent=2)+"\n")
    rows=BoundedRecords(); work=[];cycles=[];pacer=CyclePacer(rt.profile);gc_audit=GCAudit();began=time.monotonic();cpu=time.process_time();error=None;summary={}
    last=[None,None]; extrema={};stop_start=None;stop_rest=None;stop_arm_velocity=None;collision_rows=[];last_collision_check=None
    def sink(o,verdict,reference,wheels):
        nonlocal last_collision_check
        sample=rt.collision_sample
        if sample is not None and sample["checked_ns"]!=last_collision_check:
            row={**sample,"result":asdict(sample["result"])}
            if row.get("coverage") is not None:row["coverage"]=asdict(row["coverage"])
            collision_rows.append(row)
            last_collision_check=sample["checked_ns"]
        raw=o.original
        rows.append(dict(revision=raw.revision,sample_ns=raw.sample_ns,simulation_s=raw.simulation_time_s,
            support_enabled=o.support_enabled,q=o.body.position.tolist(),v=o.body.velocity.tolist(),a=o.body.acceleration.tolist(),
            effort=o.body_effort.tolist(),wheel_q=o.wheels.position.tolist(),wheel_v=o.wheels.velocity.tolist(),
            wheel_a=o.wheels.acceleration.tolist(),reference_wheel_v=wheels.velocity.tolist(),reference_wheel_a=wheels.acceleration.tolist(),wheel_effort=o.wheel_effort.tolist(),root_q=raw.qpos[:7].tolist(),
            root_v=raw.qvel[:6].tolist(),root_a=raw.qacc[:6].tolist(),reference_q=reference.position.tolist(),
            reference_v=reference.velocity.tolist(),reference_a=reference.acceleration.tolist(),
            wrist_world={n:raw.wrists[n][0].tolist() for n in ("left","right")},
            wrist_base={n:raw.wrist_in_base(n)[0].tolist() for n in ("left","right")},
            accepted=verdict.accepted,reasons=verdict.reasons))
    def cycle(health=True):
        token=pacer.begin()
        if health:fixture.health()
        record=rt.step(sink=sink);work.append(record["work_ns"])
        complete=pacer.finish(token,record)
        cycles.append(dict(record,**{k:v for k,v in complete.items() if k not in record},enabled=rt.plant.support_enabled,
            phase=rt.operations.phase,at_ns=record['owner_completed_ns'],stimulus_work_ns=record['owner_started_ns']-token[0]))
        pacer.wait(complete)
    try:
        # Cold passive equilibrium and worker startup, with no authority.
        warmup_deadline=time.monotonic()+12.
        for i in range(300):
            cycle(False)
            if time.monotonic()>warmup_deadline:break
            coverage=rt.collision_coverage
            if (i>=19 and all(w.ready.is_set() for w in rt.workers.values()) and
                    rt.collision_monitor.ready and coverage is not None and coverage.result is not None and
                    coverage.result.accepted and time.monotonic_ns()+2_000_000<coverage.coverage_deadline_ns):break
        assert all(w.ready.is_set() for w in rt.workers.values()),"IK workers not ready"
        assert rt.collision_monitor.ready and rt.collision_coverage.result is not None, "collision worker not ready"
        fixture.health()
        assert fixture.state("y",False).accepted
        ack=fixture.state("y",True);assert ack.accepted and ack.reason=="enable_acknowledged",ack
        # Enable starts a new collision-monitor epoch. Do not acquire with a
        # stale Y-down lease if the release is temporarily rejected while the
        # new measured-coverage epoch is being established.
        released=False
        for _ in range(50):
            cycle()
            ack=fixture.state("y",False)
            if ack.accepted:released=True;break
        assert released,"Y release not acknowledged after Enable"
        assert fixture.action("calibrate").accepted
        fixture.health();fixture.acquire()
        q0=rt.body.state.position.copy()
        motion=time.monotonic();stopped=False
        while time.monotonic()-motion<args.seconds:
            token=pacer.begin();t=time.monotonic()-motion
            fixture.health(neutral=t<.2 or t>args.seconds-2)
            # Keep goals at initial torso height while measured lift moves.
            # Bend before lift starts; retain reach reserve on the later return.
            desired=arm_posture(q0,course_arm_time(t,args.seconds))
            qpos=rt.last_observation.qpos.copy();qpos[rt.plant.body_qids]=desired
            goals=rt.model.wrist_poses(qpos)
            if t<args.seconds-2:
                for side in ("left","right"):fixture.arm(side,Pose(tuple(goals[side].translation),matrix_quaternion(goals[side].rotation)))
                yaw=.24*math.sin(t);pitch=.15*math.sin(.7*t)
                head=(math.sin(pitch/2)*math.cos(yaw/2),math.cos(pitch/2)*math.sin(yaw/2),-math.sin(pitch/2)*math.sin(yaw/2),math.cos(pitch/2)*math.cos(yaw/2))
                ack=fixture.action("head",presented_frame=fixture.shown(),head_orientation=head);assert ack.accepted,ack
                drive=-.65 if .3<t<8 else 0.
                torso=-.7 if 3<t<6 else .7 if 7<t<10 else 0.
                turn=.65 if args.include_turn and 9<t<12 else 0.
                controls=BodyControls((turn,drive),(0.,torso),False,False)
                ack=fixture.action("body",presented_frame=fixture.shown(),body_controls=controls);assert ack.accepted,ack
            elif not stopped:
                stop_arm_velocity=float(max(abs(rt.last_observation.arm_velocity)))
                stop_start=time.monotonic_ns();assert fixture.state("b",True).accepted;stopped=True
            record=rt.step(sink=sink);work.append(record["work_ns"])
            complete=pacer.finish(token,record)
            cycles.append(dict(record,**{k:v for k,v in complete.items() if k not in record},enabled=rt.plant.support_enabled,
                phase=rt.operations.phase,at_ns=record['owner_completed_ns'],stimulus_work_ns=record['owner_started_ns']-token[0]))
            if stopped and stop_rest is None and rt.at_rest(time.monotonic_ns()):stop_rest=time.monotonic_ns()
            if rt.faults:raise AssertionError(rt.faults[:3])
            pacer.wait(complete)
        summary.update(stop_arm_velocity=stop_arm_velocity,stop_latched=rt.supervisor.stop_latched,stop_rest_s=None if stop_rest is None else (stop_rest-stop_start)/1e9)
    except BaseException:
        error=traceback.format_exc()
        monitor=rt.collision_monitor
        if monitor is not None:
            error+='\nCollision worker: '+repr(dict(ready=monitor.worker.ready.is_set(),health=monitor.worker.health.value,
                initialization_error=bytes(monitor.worker.initialization_error).decode(errors='replace').rstrip('\0'),
                exitcode=monitor.worker.process.exitcode,accepted=monitor.accepted,last_rejection=monitor.last_rejection))+'\n'
        (out/"failure.txt").write_text(error)
    finally:
        cleanup=rt.close()
        gc_receipt=gc_audit.close()
        recording=dict(measurements=rows.receipt(),commands=fixture.command_rows.receipt())
        (out/"gc.json").write_text(json.dumps(gc_receipt,indent=2)+"\n")
        with (out/"measurements.jsonl").open("w") as f:
            for row in rows:f.write(json.dumps(row,separators=(",",":"))+"\n")
        with (out/"commands.jsonl").open("w") as f:
            for row in fixture.command_rows:f.write(json.dumps(row,separators=(",",":"))+"\n")
        (out/"cycles.json").write_text(json.dumps(cycles,indent=2)+"\n")
        (out/"collisions.json").write_text(json.dumps(dict(declaration=rt.collision.declaration if rt.collision else None,samples=collision_rows,events=[e for e in rt.events if e.get("kind")=="collision_hold"]),indent=2)+"\n")
        rows=list(rows);fixture.command_rows=list(fixture.command_rows)
        a=np.array([r["q"] for r in rows]);v=np.array([r["v"] for r in rows]);reference=np.array([r["reference_q"] for r in rows])
        for side in (("left","right") if rows else ()):
            p=np.array([r["wrist_base"][side] for r in rows]);extent=np.linalg.norm(p-p[0],axis=1)
            extrema[side]=dict(excursion_m=float(max(extent)),peak_tcp_speed_m_s=float(max(np.linalg.norm(np.diff(p,axis=0),axis=1)/.002)))
        active_work=[r["work_ns"] for r in cycles if r["enabled"]]
        useful=all(extrema[n]["excursion_m"]>=.25 and extrema[n]["peak_tcp_speed_m_s"]>=.15 for n in ("left","right")) if rows else False
        requested={}
        for side in ("left","right"):
            commands=[r["intent"] for r in fixture.command_rows if r["kind"]=="intent" and r["intent"]["channel"]==side]
            if commands:
                positions=np.array([r["goal"]["position"] for r in commands])
                requested[side]=float(max(np.linalg.norm(positions-positions[0],axis=1)))
        summary.update(requested_excursion_m=requested)
        loaded={name:str(Path(module.__file__).resolve()) for name,module in sys.modules.items() if name.startswith("teleop_v2") and getattr(module,"__file__",None)}
        assert all(Path(path).is_relative_to(candidate/"src") for path in loaded.values()),"foreign production import"
        provenance["loaded_production_modules"]=loaded
        (out/"provenance.json").write_text(json.dumps(provenance,indent=2)+"\n")
        summary.update(recording=recording,gc=gc_receipt,final_pacing_tail=pacer.previous_wait,
            schema="minimal-functional-diagnostic-v1",success=all(v["complete"] for v in recording.values()) and error is None and useful and rt.stats["targets"]>0 and stop_arm_velocity is not None and stop_arm_velocity>.01,error=error,
            useful_arm_motion=useful,active_work_ms=dict(p99=float(np.percentile(active_work,99)/1e6) if active_work else 0.,maximum=float(max(active_work,default=0)/1e6)),
            authority_fixture="synthetic-controller and synthetic presented-frame declarations; no pixels/Quest/network",qualification="NOT_G1_NOT_HARDWARE_SAFE",
            source=str(task),import_path=sys.modules["teleop_v2"].__file__,elapsed_s=time.monotonic()-began,
            owner_process_cpu_s=time.process_time()-cpu,simulation_s=rt.plant.data.time,substeps=len(rows),stats=rt.stats,
            faults=rt.faults,cleanup=cleanup,motion=extrema,body_span=np.ptp(a,axis=0).tolist() if rows else [],
            max_tracking_error=np.max(abs(a-reference),axis=0).tolist() if rows else [],max_body_velocity=np.max(abs(v),axis=0).tolist() if rows else [],
            work_ms=dict(median=float(np.median(work)/1e6),p99=float(np.percentile(work,99)/1e6),maximum=float(max(work,default=0)/1e6)),
            timing_scope="private diagnostic, competing host work unknown; not formal timing")
        (out/"result.json").write_text(json.dumps(summary,indent=2)+"\n")
        def event_value(value):
            if is_dataclass(value):return asdict(value)
            raise TypeError('unsupported event value: '+type(value).__name__)
        (out/"events.json").write_text(json.dumps(list(rt.events),indent=2,default=event_value)+"\n")
        print(json.dumps({k:summary[k] for k in ("success","error","elapsed_s","simulation_s","stats","motion","work_ms","faults","stop_rest_s") if k in summary},indent=2))
    if not summary["success"]:raise SystemExit(1)

if __name__=="__main__":main()
