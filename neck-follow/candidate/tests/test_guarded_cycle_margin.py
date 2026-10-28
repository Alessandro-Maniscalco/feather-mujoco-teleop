"""Equivalent batching retains original guards and original evidence."""
from pathlib import Path
import importlib.util,sys,pickle
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from test_simple_body_runtime import configuration
from test_region_runtime_real import real_setup,make_guard
from teleop_v2.motion import JointState
from teleop_v2.body_numeric_guard import NumericGuard,RegionNumericChecks
from teleop_v2.body_dynamics import BodyMeasuredGuard
from teleop_v2.region_stopping_guard import RegionGuard

@pytest.mark.parametrize("fault",("healthy","tracking","velocity","acceleration","wheelvelocity","wheeltracking",
    "jerk","position","wheeljerk","nan","shape","context","stale","root","authority","mode"))
def test_batched_native_region_decision_matches_python_precedence(real_setup,fault):
    s=real_setup
    numeric=NumericGuard(s.plant,__import__("teleop_v2.body_dynamics",fromlist=["DynamicsLimits"]).DynamicsLimits(s.wheels,s.configuration.load()[2].root))
    baseline,_=make_guard(s)
    batched=RegionGuard(s.certificate,s.profile,s.wheels,expected_context=s.context,stopping_kernel=s.kernel,
        expected_stopping_kernel_identity=s.kernel.identity,numeric_guard=numeric)
    q=s.state.position.copy();v=np.zeros(20);a=np.zeros(20)
    reference=JointState.create(q,v,a);measured=JointState.create(q,v,a);nxt=JointState.create(q,v,a)
    wheel=JointState.create(np.zeros(3));mw=wheel;nw=wheel
    origin=s.plant.data.qpos.copy();context=s.context;now=1000000;measurement=1000000;authority=True;mode="ordinary"
    if fault=="tracking":measured.position[0]+=.003;origin[s.plant.body_qids]=measured.position
    if fault=="velocity":measured.velocity[0]=2.
    if fault=="acceleration":measured.acceleration[0]=20.
    if fault=="wheelvelocity":mw=JointState.create(np.zeros(3),[100.,0.,0.])
    if fault=="wheeltracking":mw=JointState.create(np.zeros(3),[1.,0.,0.])
    if fault=="jerk":nxt.acceleration[0]=10.
    if fault=="position":nxt.position[0]+=.01
    if fault=="wheeljerk":nw=JointState.create(np.zeros(3),[1.,0.,0.])
    if fault=="nan":measured.velocity[0]=np.nan
    if fault=="shape":measured=SimpleNamespace(position=np.zeros(19),velocity=v,acceleration=a)
    if fault=="context":context=replace(context,scene="0"*64)
    if fault=="stale":now=300000000
    if fault=="root":origin[2]+=.01
    if fault=="authority":authority=False
    if fault=="mode":mode="invalid"
    kwargs=dict(wheel_reference=wheel,measured_wheels=mw,next_wheels=nw,origin_qpos=origin,
        now_ns=now,measurement_ns=measurement,context=context,authority_valid=authority,mode=mode)
    assert baseline.assess(reference,measured,nxt,**kwargs)==batched.assess(reference,measured,nxt,**kwargs)



@pytest.mark.parametrize("side",("left","right","head","torso","steering","wheels"))
def test_native_comparisons_match_original_moving_and_boundary_arithmetic(real_setup,side):
    from teleop_v2.stopping_reserve import transition_valid
    s=real_setup;numeric=NumericGuard(s.plant,s.configuration.load()[2]).region_checks(s.profile,s.wheels)
    rng=np.random.default_rng(712)
    for sample in range(80):
        q=s.state.position.copy();v=rng.uniform(-.2,.2,20);a=rng.uniform(-.1,.1,20)
        jerk=rng.uniform(-1.,1.,20)*s.profile.reference_jerk
        dt=.002
        nxt=JointState.create(q+v*dt+a*dt*dt/2+jerk*dt**3/6,v+a*dt+jerk*dt*dt/2,a+jerk*dt)
        current=JointState.create(q,v,a);measured=JointState.create(q,v,a)
        wv=rng.uniform(-.1,.1,3);wa=rng.uniform(-.2,.2,3);wj=rng.uniform(-40.,40.,3)
        wheel=JointState.create(np.zeros(3),wv,wa)
        nw=JointState.create(wv*dt+wa*dt*dt/2+wj*dt**3/6,wv+wa*dt+wj*dt*dt/2,wa+wj*dt)
        if sample%2:
            i={"left":0,"right":7,"head":14,"torso":16,"steering":17,"wheels":0}[side]
            target=nw if side=="wheels"else nxt
            cap=s.wheels.reference_jerk_rad_s3 if side=="wheels"else s.profile.reference_jerk[i]
            target.acceleration[i]= (wheel if side=="wheels"else current).acceleration[i]+cap*dt+2e-10+(1e-12 if sample%4==1 else -1e-12)
        actual=numeric.evaluate(current,measured,wheel,wheel,nxt,nw);assert actual is not None
        assert actual[3]==transition_valid(current,nxt,s.profile)
        W=s.wheels;tol=2e-10
        expected=not(np.any(abs(nw.acceleration-wa)>W.reference_jerk*.002+tol)or
            np.any(abs(nw.velocity-wv-wa*.002)>.5*W.reference_jerk*.002**2+tol)or
            np.any(abs(nw.position-wheel.position-wv*.002-.5*wa*.002**2)>W.reference_jerk*.002**3/6+tol))
        assert actual[4]==expected

def test_native_batch_rejects_extended_buffers_instead_of_trusting_them(real_setup):
    s=real_setup;numeric=NumericGuard(s.plant,s.configuration.load()[2]).region_checks(s.profile,s.wheels)
    wheel=JointState.create(np.zeros(3))
    for values in(np.zeros(40)[::2],np.zeros(20,dtype=np.float32),np.zeros(20,dtype=">f8"),np.full(20,np.nan)):
        bad=SimpleNamespace(position=values,velocity=s.state.velocity,acceleration=s.state.acceleration)
        assert numeric.evaluate(bad,s.state,wheel,wheel,s.state,wheel)is None


@pytest.fixture(scope="module")
def interval_sample(real_setup):
    from unittest.mock import patch
    from teleop_v2.simple_body_runtime import SimpleBodyRuntime
    import test_body_runtime as baseline
    sample=real_setup
    with patch.object(baseline,"BodyRuntime",lambda cfg,**kw:SimpleBodyRuntime(cfg,workers=False,motion_guard=sample.binding,**{k:v for k,v in kw.items()if k!="workers"})):
        r=baseline.OwnerRig(sample.configuration)
    try:
        r.step=r.runtime.step
        r.advance()
        event=next(e.copy()for e in reversed(r.runtime.events)if e["kind"]=="guarded_motion_interval")
        event.update(actuation_checked_ns=event["checked_ns"],actuation_fenced_ns=event["checked_ns"])
        return event
    finally:r.close()

def test_owned_interval_bytes_freeze_values_and_preserve_field_order(interval_sample):
    from teleop_v2.body_evidence import owned_interval_bytes,decode_owned_interval,_clean_body_interval
    event=dict(reversed(tuple(interval_sample.items())))
    expected=pickle.dumps(_clean_body_interval(event),protocol=5)
    raw=owned_interval_bytes(event,32768);event["reason"]="mutated after submission"
    assert pickle.dumps(_clean_body_interval(decode_owned_interval(raw,32768)),protocol=5)==expected

def test_existing_writer_normalizes_exact_durable_originals(interval_sample,tmp_path):
    from teleop_v2.body_evidence import _clean_body_interval
    from teleop_v2.stream_recording import StreamingRecorder,read_records
    r=StreamingRecorder(tmp_path/"records",capacity=8,min_free_bytes=1,segment_bytes=4096)
    number=r.stream("runtime-events",{"encoding":"owned-pickle5","producer_normalization":"owned-body-interval-v1"})
    expected=pickle.dumps(_clean_body_interval(interval_sample),protocol=5)
    try:
        assert r.offer_body_interval(number,interval_sample)
        receipt=r.close();assert receipt["drained"]
        actual=[raw for _,stream,raw in read_records(r.directory)if stream==number]
        assert actual==[expected]
    finally:r.close()

@pytest.mark.parametrize("fault",("schema","mutable_vector","metadata","oversize"))
def test_rejected_internal_interval_prevents_complete_drain(interval_sample,tmp_path,fault):
    from teleop_v2.stream_recording import StreamingRecorder
    r=StreamingRecorder(tmp_path/"records",capacity=8,min_free_bytes=1)
    number=r.stream("runtime-events",{"encoding":"owned-pickle5","producer_normalization":"owned-body-interval-v1"})
    event=interval_sample.copy()
    if fault=="schema":event["extra"]="unsupported"
    if fault=="mutable_vector":event["next_body"]=JointState.create(event["next_body"].position)
    if fault=="metadata":event["operation"]={"x":object()}
    if fault=="oversize":event["scope"]="x"*32768
    try:
        assert r.offer_body_interval(number,event)is False
        receipt=r.close();assert not receipt["drained"]and receipt["dropped"]==1
    finally:r.close()

@pytest.mark.parametrize("fault",("registration","envelope","crc"))
def test_writer_raw_failures_remain_explicit(interval_sample,tmp_path,fault):
    import os,signal,time
    from teleop_v2.body_evidence import owned_interval_bytes
    from teleop_v2.stream_recording import StreamingRecorder,BODY_INTERVAL_FLAG,HEADER,SLOT
    r=StreamingRecorder(tmp_path/"records",capacity=8,min_free_bytes=1)
    metadata={"encoding":"owned-pickle5"}
    if fault!="registration":metadata["producer_normalization"]="owned-body-interval-v1"
    number=r.stream("runtime-events",metadata)
    deadline=time.monotonic()+2
    while r.ring.load(0)!=r.ring.load(8)and time.monotonic()<deadline:time.sleep(.001)
    os.kill(r.process.pid,signal.SIGSTOP)
    try:
        raw=pickle.dumps(("bad",))if fault=="envelope"else owned_interval_bytes(interval_sample,32768)
        head=r.ring.load(0);assert r.offer(number|BODY_INTERVAL_FLAG,raw)
        if fault=="crc":
            offset=HEADER+(head%r.ring.capacity)*r.ring.stride+SLOT.size
            r.ring.memory.buf[offset]^=1
        os.kill(r.process.pid,signal.SIGCONT)
        deadline=time.monotonic()+2
        while r.ring.load(16)==1 and time.monotonic()<deadline:time.sleep(.001)
        receipt=r.close();assert not receipt["drained"]and receipt["writer_state"]==3
    finally:
        if r.process.is_alive():os.kill(r.process.pid,signal.SIGCONT)
        r.close()

def test_normalized_expansion_cannot_exceed_original_ring_bound(interval_sample,tmp_path):
    from teleop_v2.body_evidence import owned_interval_bytes,_clean_body_interval
    from teleop_v2.stream_recording import StreamingRecorder
    event=interval_sample.copy()
    for key,n in(("current_body",20),("next_body",20),("current_wheels",3),("next_wheels",3)):
        state=JointState(*(np.full(n,np.nan)for _ in range(3)))
        for values in(state.position,state.velocity,state.acceleration):values.flags.writeable=False
        event[key]=state
    raw=owned_interval_bytes(event,65536);normalized=pickle.dumps(_clean_body_interval(event),protocol=5)
    bound=max(1024,len(raw)+1)
    assert bound<len(normalized)
    r=StreamingRecorder(tmp_path/"records",capacity=8,max_payload=bound,min_free_bytes=1)
    number=r.stream("runtime-events",{"encoding":"owned-pickle5","producer_normalization":"owned-body-interval-v1"})
    try:
        assert r.offer_body_interval(number,event)
        receipt=r.close();assert not receipt["drained"]and receipt["writer_state"]==3
    finally:r.close()

def test_real_park_operation_remains_a_bounded_exact_owned_envelope(real_setup):
    from unittest.mock import patch
    from teleop_v2.simple_body_runtime import SimpleBodyRuntime
    from teleop_v2.body_evidence import owned_interval_bytes,decode_owned_interval,_clean_body_interval
    import test_body_runtime as baseline
    sample=real_setup
    with patch.object(baseline,"BodyRuntime",lambda cfg,**kw:SimpleBodyRuntime(cfg,workers=False,motion_guard=sample.binding,**{k:v for k,v in kw.items()if k!="workers"})):
        r=baseline.OwnerRig(sample.configuration)
    try:
        r.enable();assert r.disable().reason=="disable_requested"
        assert r.runtime.operations.operation is not None
        r.advance()
        event=next(e.copy()for e in reversed(r.runtime.events)if e["kind"]=="guarded_motion_interval"and e["operation"]is not None)
        event.update(actuation_checked_ns=event["checked_ns"],actuation_fenced_ns=event["checked_ns"])
        raw=owned_interval_bytes(event,32768)
        original=_clean_body_interval(event);restored=_clean_body_interval(decode_owned_interval(raw,32768))
        # R21 binds exact durable types, key order and numeric values. Python
        # pickle memo/alias byte identity is deliberately not the contract.
        import struct
        def exact(a,b):
            assert type(a) is type(b)
            if type(a) is dict:
                assert len(a)==len(b)
                for ka,kb in zip(a,b):
                    exact(ka,kb);exact(a[ka],b[kb])
            elif type(a) is list:
                assert len(a)==len(b)
                for x,y in zip(a,b):exact(x,y)
            elif type(a) is float:
                assert struct.pack("!d",a)==struct.pack("!d",b)
            else:assert a==b
        exact(original,restored)
    finally:r.close()
