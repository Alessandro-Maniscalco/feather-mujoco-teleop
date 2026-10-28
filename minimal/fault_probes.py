"""Private bounded fault stimuli/readers; synthetic witnesses grant no media verdict."""
from contextlib import contextmanager
from dataclasses import asdict, is_dataclass, replace
from pathlib import Path
import gzip, hashlib, json, os, sys, time
import numpy as np
TASK=Path(__file__).resolve().parent.parent
CANDIDATE=Path(os.environ.get("TELEOP_MINIMAL_TEST_CANDIDATE", str(TASK/"candidate")))
sys.path[:0]=[str(CANDIDATE/"src"), str(TASK/"minimal")]
from runtime import MinimalRuntime, configuration
from demo import Fixture
from teleop_v2.domain import Intent, MotionMode
from teleop_v2.mapping import Pose, matrix_quaternion
from teleop_v2.workers import Result

def dataclass_json(value):
    if is_dataclass(value) and not isinstance(value,type):return asdict(value)
    raise TypeError(f"{type(value).__name__} is not JSON serializable")

class Probe:
    """At most six commanded seconds; originals are bounded/compressed after close."""
    def __init__(self):
        self.rt=MinimalRuntime(configuration(CANDIDATE), workers=False)
        self.fixture=Fixture(self.rt); self.intervals=[]; self.commands=0; self.command_started=None
    def record_interval(self, measured, verdict, candidate, wheels):
        bound=self.rt.last_applied_interval
        authority={name:dict(mode=mode,deadline_ns=deadline)
            for name,mode,deadline,*_ in bound["axes"]}
        self.intervals.append(dict(before_ns=bound["fence_ns"], sample_ns=measured.original.sample_ns,
            simulation_s=measured.original.simulation_time_s,revision=measured.original.revision,
            q=measured.body.position.tolist(),v=measured.body.velocity.tolist(),
            a=measured.body.acceleration.tolist(), effort=measured.body_effort.tolist(),
            reference_q=candidate.position.tolist(),reference_v=candidate.velocity.tolist(),
            reference_a=candidate.acceleration.tolist(),authority=authority))
        if len(self.intervals)>10000:raise AssertionError("bounded_probe_capacity")
    def cycle(self, health=True):
        begin=time.monotonic()
        if health:self.fixture.health()
        verdicts=[]
        def sink(o,g,r,w):
            self.record_interval(o,g,r,w);verdicts.append(g.accepted)
        self.rt.step(sink=sink)
        assert all(verdicts),self.rt.faults
        time.sleep(max(0.,.04-(time.monotonic()-begin)))
    def enable(self):
        f=self.fixture
        for _ in range(6):self.cycle()
        assert f.state("y",False).accepted
        ack=f.state("y",True);assert ack.accepted and ack.reason=="enable_acknowledged",ack
        f.health();assert f.state("y",False).accepted;f.health();assert f.action("calibrate").accepted
        f.health();f.acquire();assert not self.rt.collision_recovery
    def target(self,side="left",offset=.3):
        now=time.monotonic_ns()
        if self.command_started is None:self.command_started=now
        assert now-self.command_started<=6_000_000_000,"six_second_command_ceiling"
        f=self.fixture;rt=self.rt
        q=rt.body.state.position.copy();ix=slice(0,7) if side=="left" else slice(7,14)
        target=q[ix].copy();target[0]=rt.plant.park_position[ix][0]+(offset if side=="left" else -offset)
        pose=rt.model.wrist_poses(rt.last_observation.qpos)[side]
        key=("intent",side);f.seq[key]=f.seq.get(key,0)+1
        intent=Intent(side,"operator",rt.supervisor.stamp(side),f.seq[key],f.proof.map(now,now),
            Pose(tuple(pose.translation),matrix_quaternion(pose.rotation)),f.frame,"sim")
        assert rt.supervisor.submit_intent(intent,now)
        rt._replace(side,target,intent.source,now);rt.arm_intents[side]=intent
        rt.supervisor.channels[side].mode=MotionMode.ACTIVE
        self.fixture.command_rows.append(dict(kind="injected_accepted_target",intent=asdict(intent),
            target=target.tolist(),deadline_ns=self.rt.body.deadline(side)))
        self.commands+=1
        return intent
    def result(self,intent,**changes):
        now=time.monotonic_ns();deadline=now+35_000_000;identity="injected-result"
        payload=dict(accepted=True,target=self.rt.body.state.position[:7].tolist(),
            configuration=self.rt.configuration.identity,model=self.rt.model.identity)
        fields=dict(identity=identity,deadline_ns=deadline,started_ns=now-2,finished_ns=now-1,payload=payload,error=None)
        fields.update(changes)
        self.rt.pending["left"]=(identity,intent,now-3,deadline)
        return Result(**fields)
    def save(self,path):
        path=Path(path);path.mkdir(parents=True,exist_ok=False)
        with gzip.open(path/"intervals.jsonl.gz","wt",compresslevel=6) as out:
            for row in self.intervals:out.write(json.dumps(row,separators=(",",":"))+"\n")
        with gzip.open(path/"actions.jsonl.gz","wt",compresslevel=6) as out:
            for row in self.fixture.command_rows:out.write(json.dumps(row,separators=(",",":"))+"\n")
        (path/"summary.json").write_text(json.dumps(dict(schema="minimal-fault-probe-v1",
            authority_fixture="synthetic controller/presentation; no RGB/network",command_count=self.commands,
            intervals=len(self.intervals),faults=self.rt.faults,events=list(self.rt.events),
            configuration=self.rt.configuration.identity,model=self.rt.model.identity,
            source={str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in
                (Path(sys.modules[MinimalRuntime.__module__].__file__),Path(__file__))}),indent=2,default=dataclass_json)+"\n")
    def close(self):
        self.rt.workers={};return self.rt.close()

@contextmanager
def enabled_probe():
    probe=Probe()
    try:probe.enable();yield probe
    finally:probe.close()

def read_expiry_intervals(rows, *, axis="left", expiry_ns=None):
    """Independent original-time reader; reject missing, regressing or stale pursuit."""
    if not rows:raise ValueError("missing_original_intervals")
    previous=None; pursuit=0
    for row in rows:
        key=(row["revision"],row["sample_ns"],row["simulation_s"])
        if previous is not None and not all(a>b for a,b in zip(key,previous)):
            raise ValueError("nonadvancing_original_intervals")
        previous=key
        grant=row["authority"][axis]
        if grant["mode"]=="pursuit":
            pursuit+=1;deadline=grant["deadline_ns"]
            if expiry_ns is not None and deadline!=expiry_ns:raise ValueError("renewed_original_deadline")
            if row["before_ns"]+2_000_000>=deadline:raise ValueError("pursuit_crosses_original_expiry")
        for name in ("q","v","a","effort","reference_q","reference_v","reference_a"):
            if not np.all(np.isfinite(row[name])):raise ValueError("nonfinite_original_interval")
    return dict(intervals=len(rows),pursuit_intervals=pursuit)

# Root-owned actual service scenarios: do not start services or signal from here.
ACTUAL_SCENARIOS={
 "input_expiry":dict(stimulus="Pause only original pose input; keep presentation/health current",expiry_ms=200),
 "video_expiry":dict(stimulus="Freeze actual presented capture; keep original input and control current",expiry_ms=500),
 "feedback_expiry":dict(stimulus="Withhold one original measured feedback publication; keep input/media current",expiry_ms=250),
 "ik_stall":dict(stimulus="Exact owned left/right IK pidfd SIGSTOP; independent timer resumes at 5/20/100/500ms",expiry_ms=200),
 "ik_death":dict(stimulus="Exact owned left/right IK pidfd SIGKILL while moving; original cleanup receipt",expiry_ms=200),
 "transport_death":dict(stimulus="Exact owned native transport pidfd SIGKILL while both arms move; permanent health fence",expiry_ms=200),
 "operator_death":dict(stimulus="Exact owned operator-view/encoder pidfd death while moving; explicit external_fault",expiry_ms=0),
 "owner_death":dict(stimulus="Exact owner pidfd death; verify owned children/ports and disabled fresh restart",expiry_ms=None),
}


def trigger_short_fault(runtime, scenario, inject):
    """Callable root-service boundary; inject must own exact pidfd/service identity.

    Caller provides authenticated source/media and its own bounded cycle loop.
    This function never signals, connects, starts services, or rearms.
    """
    if scenario not in ACTUAL_SCENARIOS:raise ValueError("declared_scenario_required")
    o=runtime.last_observation
    sides=("left","right")
    if not runtime.plant.support_enabled or not runtime.supervisor.operator_enabled:
        raise ValueError("nonvacuous_enabled_motion_required")
    if not all(runtime.supervisor.channels[n].grabbed for n in sides):
        raise ValueError("both_acquired_arms_required")
    if not all(np.max(abs(o.arm_velocity[0:7] if n=="left" else o.arm_velocity[7:14]))>=.001 for n in sides):
        raise ValueError("independent_measured_moving_sample_required")
    before=time.monotonic_ns()
    original=dict(sample_ns=o.sample_ns,revision=o.revision,simulation_s=o.simulation_time_s,
        q=o.arm_position.tolist(),v=o.arm_velocity.tolist(),
        arm_sources={n:None if runtime.arm_intents[n] is None else asdict(runtime.arm_intents[n].source) for n in sides},
        deadlines={n:runtime.body.deadline(n) for n in sides})
    receipt=inject()
    return dict(scenario=scenario,before_ns=before,after_ns=time.monotonic_ns(),original=original,owned_injection=receipt)


def read_brake_intervals(rows, *, trigger_ns, side="left"):
    """F11 numerical brake/rest reader, independent of removed certificates."""
    read_expiry_intervals(rows,axis=side)
    indexes=slice(0,7) if side=="left" else slice(7,14)
    selected=[r for r in rows if r["before_ns"]>=trigger_ns]
    if not selected:raise ValueError("missing_braking_originals")
    origin=np.array(selected[0]["q"])[indexes];sim0=selected[0]["simulation_s"]
    quiet_start=None;confirmed=None;maxtravel=0.;previous=None
    for r in selected:
        if r["authority"][side]["mode"]=="pursuit":raise ValueError("ordinary_pursuit_after_brake_trigger")
        q=np.array(r["q"])[indexes];v=np.array(r["v"])[indexes];a=np.array(r["a"])[indexes]
        rv=np.array(r["reference_v"])[indexes];ra=np.array(r["reference_a"])[indexes]
        if np.max(abs(v))>1.2+1e-9 or np.max(abs(a))>12+1e-9:raise ValueError("measured_brake_limit")
        if np.max(abs(np.array(r["effort"])[indexes]))>100+1e-9:raise ValueError("brake_effort_limit")
        if np.max(abs(q-np.array(r["reference_q"])[indexes]))>.002+1e-9:raise ValueError("brake_tracking_limit")
        if previous is not None:
            dt=r["simulation_s"]-previous["simulation_s"]
            if abs(dt-.002)>1e-9:raise ValueError("missing_physics_interval")
            if np.max(abs(a-np.array(previous["a"])[indexes]))/dt>480+1e-6:raise ValueError("measured_brake_jerk")
        maxtravel=max(maxtravel,float(np.max(abs(q-origin))))
        if maxtravel>.10+1e-9:raise ValueError("brake_travel_limit")
        quiet=np.max(abs(v))<=.002 and np.max(abs(a))<=.20 and np.max(abs(rv))<=1e-12 and np.max(abs(ra))<=1e-9
        if not quiet:quiet_start=None
        elif quiet_start is None:quiet_start=r
        elif r["sample_ns"]-quiet_start["sample_ns"]>=100_000_000 and r["simulation_s"]-quiet_start["simulation_s"]>=.1-1e-9:
            confirmed=r;break
        previous=r
    if confirmed is None:raise ValueError("missing_continuous_measured_rest")
    first_s=(quiet_start["sample_ns"]-trigger_ns)/1e9
    if first_s>.8 or quiet_start["simulation_s"]-sim0>.8+1e-9:raise ValueError("brake_time_limit")
    return dict(side=side,first_measured_rest_s=first_s,confirmed_rest_s=(confirmed["sample_ns"]-trigger_ns)/1e9,
        max_travel_rad=maxtravel,rest_wall_ns=confirmed["sample_ns"]-quiet_start["sample_ns"],
        rest_simulation_s=confirmed["simulation_s"]-quiet_start["simulation_s"])
