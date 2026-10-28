"""Real compiled geometry/native guard integration; component tests, not formal timing."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import hashlib,json,time,pickle
import numpy as np
import pytest
from test_simple_body_runtime import configuration
from teleop_v2.qualified_region import guard_context,qualify_stopping_cells,digest
from teleop_v2.native_stopping_reserve import NativeStoppingKernel
from teleop_v2.region_cache import RegionCache,RegionBuilder,RegionRequest,RegionBuildResult,builder_identity
from teleop_v2.region_stopping_guard import RegionGuard
from teleop_v2.simple_body_runtime import SimpleBodyRuntime
from teleop_v2.target_references import TargetBodyReferences
from teleop_v2.motion import JointState
from teleop_v2.region_service import RegionService
from teleop_v2.workers import Result,DeferredResult
from test_region_service import Worker

ROOT=Path(__file__).parents[1]
SHA=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
@pytest.fixture(scope="module")
def real_setup(configuration,tmp_path_factory):
    plant=configuration.plant();geometry=configuration.geometry(plant.model)
    _,profile,dynamics,_=configuration.load();ctx=guard_context(configuration,plant,geometry)
    binary=next((ROOT/"build/region-stopping-v1").glob("*.so"))
    source=ROOT/"src/teleop_v2/stopping_reserve_kernel.c";wrapper=source.with_name("native_stopping_reserve.py")
    kernel=NativeStoppingKernel(binary,SHA(binary),expected_source_sha256=SHA(source))
    q=plant.data.qpos[plant.body_qids].copy();state=JointState.create(q)
    box=kernel.stopping_set(q,state.velocity,state.acceleration,profile,reaction_s=.002)
    cert=qualify_stopping_cells(geometry,profile,box.lower[None,:],box.upper[None,:],plant.data.qpos.copy(),ctx,
        wheel_limits=dynamics.wheels,reaction_s=.002,extension=np.r_[np.full(14,.012),.08,.08,.001,.03,.03,.03])
    path=tmp_path_factory.mktemp("fresh-real-guard")/"certificate.json"
    path.write_text(json.dumps(cert.to_dict(),sort_keys=True,allow_nan=False))
    artifacts={str(p.resolve()):SHA(p)for p in(wrapper,source,binary,binary.parent/"BUILD.json")}
    binding=dict(path=str(path),sha256=SHA(path),stopping_kernel=dict(identity=kernel.identity,artifacts=artifacts))
    return SimpleNamespace(configuration=configuration,plant=plant,geometry=geometry,profile=profile,wheels=dynamics.wheels,
        context=ctx,state=state,certificate=cert,kernel=kernel,binding=binding)

def make_guard(s,cert=None):
    cert=s.certificate if cert is None else cert
    cache=RegionCache(cert,expected_builder_identity=builder_identity(s.context),max_cells=64)
    return RegionGuard(cert,s.profile,s.wheels,expected_context=s.context,region_cache=cache,
        stopping_kernel=s.kernel,expected_stopping_kernel_identity=s.kernel.identity),cache

def test_real_coldload_native_pins_and_exact_disabled_mujoco_interval(real_setup):
    s=real_setup
    with SimpleBodyRuntime(s.configuration,workers=False,motion_guard=s.binding)as rt:
        assert rt.motion_guard.runtime_artifact_paths() and rt.region_cache is not None
        rt.step(rt.last_observation.sample_ns)
        assert rt.plant.revision==20 and not rt._guard_latched
        assert np.all(rt.plant.data.actuator_force==0)
        events=[e for e in rt.events if e["kind"]=="guarded_motion_interval"]
        assert len(events)==20 and all(e["checked_before_actuation"]for e in events)
        assert all(e["recorded_after_physics_revision"]==e["upcoming_physics_revision"]for e in events)

def test_actual_guard_original_fixed_brake_runs_to_rest_after_refused_replacement(real_setup):
    s=real_setup;q=s.state.position.copy();now=1000000000
    body=TargetBodyReferences(s.state,s.profile)
    body.replace("left",q[:7]+np.r_[.15,np.zeros(6)],now+200000000,now)
    for _ in range(40):body.preview(now+2000000);body.adopt(now+2000000);now+=2000000
    body.brake("left")
    binding=body.executing_brakes(s.context)["left"][0]
    low=body.state.position.copy();high=low.copy();low[:7]=binding.box.lower;high[:7]=binding.box.upper
    cert=qualify_stopping_cells(s.geometry,s.profile,low[None,:],high[None,:],s.plant.data.qpos.copy(),s.context,
        wheel_limits=s.wheels,reaction_s=.002,extension=np.full(20,2e-10))
    guard,cache=make_guard(s,cert);wheel=JointState.create(np.zeros(3));count=0
    # Propose a new original target, do not adopt it, and resume retained brake.
    for _ in range(5):body.preview(now+2000000);body.adopt(now+2000000);now+=2000000
    original=body._refs["left"]._brake;elapsed=body._refs["left"]._elapsed
    body.replace("left",q[:7]-.2,now+200000000,now)
    candidate=body.preview(now+2000000)
    origin=s.plant.data.qpos.copy();origin[s.plant.body_qids]=body.state.position
    refused=guard.assess(body.state,body.state,candidate,wheel_reference=wheel,measured_wheels=wheel,next_wheels=wheel,
        origin_qpos=origin,now_ns=now,measurement_ns=now,context=s.context,mode="ordinary",ordinary_groups=("left",),
        executing_brakes=body.executing_brakes(s.context))
    assert not refused.accepted and refused.brake_valid,refused
    body.brake("left")
    assert body._refs["left"]._brake is original and body._refs["left"]._elapsed==elapsed
    while not body.at_rest:
        current=body.state;nxt=body.preview(now+2000000)
        origin=s.plant.data.qpos.copy();origin[s.plant.body_qids]=current.position
        d=guard.assess(current,current,nxt,wheel_reference=wheel,measured_wheels=wheel,next_wheels=wheel,
            origin_qpos=origin,now_ns=now,measurement_ns=now,context=s.context,mode="brake",ordinary_groups=(),
            executing_brakes=body.executing_brakes(s.context))
        assert d.accepted and d.brake_valid,(count,d)
        body.adopt(now+2000000);now+=2000000;count+=1
        assert count<500
    assert count>10 and np.all(body.state.velocity==0)

def test_real_builder_refusal_consumes_slot_without_double_cancel(real_setup):
    s=real_setup;guard,cache=make_guard(s)
    low=s.state.position.copy()-.1;high=s.state.position.copy()+.1
    request=RegionRequest(1,s.context,low,high,low+.01,high-.01)
    worker=Worker();events=[];service=RegionService(cache,worker,RegionBuildResult.from_dict,record=events.append,context=s.context)
    assert service.queue(request,1000)and service.dispatch(1000)
    built=RegionBuildResult(request.identity,builder_identity(s.context),s.context,None,None,{},"native_refused",1)
    job=worker.offers[0];result=Result(job.identity,job.deadline_ns,1001,1002,built.to_dict(),None)
    worker.result=DeferredResult(result.identity,result.deadline_ns,result.started_ns,result.finished_ns,result.error,pickle.dumps(result))
    service.poll(1003)
    assert service.pending is None and cache.counts["inflight"]==0 and service.counts["rejected"]==1
    assert events[-1]["kind"]=="guarded_region_refused"

def test_malformed_native_partition_isolated_from_owner_and_original_cells(real_setup):
    s=real_setup;guard,cache=make_guard(s)
    low=s.state.position.copy()-.1;high=s.state.position.copy()+.1
    request=RegionRequest(2,s.context,low,high,low+.01,high-.01)
    worker=Worker();events=[];service=RegionService(cache,worker,RegionBuildResult.from_dict,record=events.append,context=s.context)
    assert service.queue(request,1000)and service.dispatch(1000)
    witness=dict(accepted=True,model=s.context.model,geometry=s.context.geometry,pairs=s.certificate.pair_identity,
        margin_m=.1,queries=1,partition=[])
    built=RegionBuildResult(request.identity,builder_identity(s.context),s.context,(low+high)/2,(high-low)/2,witness,"native_full_cell_proved",1)
    job=worker.offers[0];result=Result(job.identity,job.deadline_ns,1001,1002,built.to_dict(),None)
    worker.result=DeferredResult(result.identity,result.deadline_ns,result.started_ns,result.finished_ns,result.error,pickle.dumps(result))
    service.poll(1003)
    assert service.pending is None and cache.counts["inflight"]==0 and cache.counts["cells"]==0
    assert service.counts["rejected"]==1 and "AttributeError"in events[-1]["reason"]
    d=guard.assess_current(s.state,s.state,wheel_reference=JointState.create(np.zeros(3)),measured_wheels=JointState.create(np.zeros(3)),
        origin_qpos=s.plant.data.qpos.copy(),now_ns=1000,measurement_ns=1000,context=s.context)
    assert d.accepted and d.brake_valid

def test_actual_private_geometry_factory_uses_pinned_origin_and_exact_request(real_setup):
    from teleop_v2.region_service import region_builder_factory
    from dataclasses import asdict
    s=real_setup;compute=region_builder_factory(s.configuration,asdict(s.context),tuple(s.certificate.origin_qpos))
    low=s.state.position-.00001;high=s.state.position+.00001
    request=RegionRequest(3,s.context,low-.01,high+.01,low,high)
    result=RegionBuildResult.from_dict(compute(dict(request=request.to_dict())))
    assert result.request_identity==request.identity and result.context==s.context
    assert result.builder_identity==builder_identity(s.context)


def test_real_owned_geometry_process_preserves_request_and_40ms_attempt(real_setup):
    from dataclasses import asdict
    from teleop_v2.workers import LatestWorker,Job
    from teleop_v2.region_service import region_builder_factory
    s=real_setup
    worker=LatestWorker(region_builder_factory,s.configuration,asdict(s.context),tuple(s.certificate.origin_qpos),
            name="private-real-region-control")
    try:
        assert worker.ready.wait(10)
        low=s.state.position-.00001;high=s.state.position+.00001
        request=RegionRequest(7,s.context,low-.01,high+.01,low,high)
        now=time.monotonic_ns();job=Job("region:original-owned-control",now+40000000,dict(request=request.to_dict()))
        assert worker.submit(job)
        end=time.monotonic()+1;deferred=None
        while deferred is None and time.monotonic()<end:
            deferred=worker.poll_deferred()
            if deferred is None:time.sleep(.002)
        assert deferred is not None
        result=deferred.materialize();built=RegionBuildResult.from_dict(result.payload)
        assert result.identity==job.identity and result.deadline_ns==job.deadline_ns
        assert now<=result.started_ns<=result.finished_ns<job.deadline_ns
        assert built.request_identity==request.identity and built.context==s.context
    finally:worker.close()

def test_real_guard_admitted_head_mujoco_motion_then_original_expiry_and_stop(real_setup):
    from teleop_v2.actions import WirePresentation
    import test_body_runtime as baseline
    s=real_setup
    with patch.object(baseline,"BodyRuntime",lambda cfg,**kw:SimpleBodyRuntime(cfg,workers=False,motion_guard=s.binding,**{k:v for k,v in kw.items()if k!="workers"})):
        r=baseline.OwnerRig(s.configuration)
    try:
        r.enable();r.advance();assert r.send(r.action("calibrate")).accepted;r.advance()
        shown=WirePresentation(r.ref,r.frame.presented_ns,r.frame.valid_until_ns)
        from scipy.spatial.transform import Rotation
        initial=r.runtime.body.state.position.copy();r.now+=1000
        down=Rotation.from_rotvec((-float(initial[15]),0.,0.))
        anchor=r.action("head",presented_frame=shown,head_orientation=tuple(down.as_quat()))
        assert r.send(anchor).accepted
        r.now+=1000
        turned=Rotation.from_rotvec((0.,.03,0.))*down
        action=r.action("head",presented_frame=shown,head_orientation=tuple(turned.as_quat()))
        assert r.send(action).accepted
        r.advance(2)
        assert abs(r.runtime.body.state.position[14]-initial[14])>1e-6
        assert not r.runtime._guard_latched
        r.advance(7)
        assert r.runtime.body.mode("head")!="pursuit"
        assert r.state("b",True).accepted;r.advance()
        assert r.s.stop_latched and not r.runtime._guard_latched
    finally:r.close()
