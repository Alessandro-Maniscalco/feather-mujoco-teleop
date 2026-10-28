"""Owned immutable polynomial encoding independently validates every receiver."""
from dataclasses import replace
import math
import struct

import numpy as np
import pytest

from teleop_v2.motion import BrakeTrajectory, JointState, MotionGenerator, PolynomialPhase, PolynomialTrajectory
from teleop_v2.polynomial_codec import MAX_BYTES, decode_polynomial, encode_polynomial
from teleop_v2.runtime import ReferenceContext, context_forecast, future_path
from test_candidate_runtime import START, due, rig
from test_result_ingress import pending_result


def moving_path():
    r,_=rig()
    return MotionGenerator(r.profile.for_side("left")).propose(r.references["left"].state,np.full(7,.01)).export()


def test_native_and_braking_coefficients_preserve_exact_boundary_samples():
    r,_=rig();path=moving_path()
    brake=BrakeTrajectory(path.sample(.023),r.profile.for_side("left")).export()
    for original in (path,brake):
        data=encode_polynomial(original);restored=decode_polynomial(data)
        assert restored.to_dict()==original.to_dict()
        times={0.,original.duration}
        for axis in original.axes:
            offset=0.
            for phase in axis:
                offset+=phase.duration
                times.update((offset,np.nextafter(offset,-math.inf),np.nextafter(offset,math.inf)))
        for t in times:
            a,b=original.sample(t),restored.sample(t)
            for field in ("position","velocity","acceleration"):
                np.testing.assert_array_equal(getattr(a,field),getattr(b,field))


def test_immutable_bytes_and_decoded_paths_cannot_alias_worker_objects():
    path=moving_path();encoded=encode_polynomial(path);first=decode_polynomial(encoded);second=decode_polynomial(encoded)
    assert type(encoded) is bytes and first is not second
    assert first.axes[0][0] is not second.axes[0][0]
    with pytest.raises(Exception): first.axes[0][0].position=100.
    object.__setattr__(path.axes[0][0],"position",100.)
    assert encode_polynomial(first)==encoded==encode_polynomial(second)


@pytest.mark.parametrize("mutation", ("magic","zero_count","oversize_count","truncated","trailing","nonbytes"))
def test_bounded_strict_structure(mutation):
    data=encode_polynomial(moving_path())
    if mutation=="magic":data=b"BAD!"+data[4:]
    if mutation=="zero_count":data=data[:12]+b"\0"+data[13:]
    if mutation=="oversize_count":data=data[:12]+bytes([33])+data[13:]
    if mutation=="truncated":data=data[:-1]
    if mutation=="trailing":data+=b"x"
    if mutation=="nonbytes":data=bytearray(data)
    with pytest.raises(ValueError):decode_polynomial(data)
    with pytest.raises(ValueError):decode_polynomial(b"x"*(MAX_BYTES+1))


@pytest.mark.parametrize("index",range(6))
@pytest.mark.parametrize("value",(math.nan,math.inf,-math.inf))
def test_every_duration_and_phase_scalar_rejects_nonfinite(index,value):
    data=bytearray(encode_polynomial(moving_path()))
    offset=4 if index==0 else 19+(index-1)*8
    struct.pack_into("!d",data,offset,value)
    with pytest.raises(ValueError):decode_polynomial(bytes(data))


def test_negative_duration_sum_and_discontinuous_join_rejected():
    original=moving_path();data=encode_polynomial(original)
    for offset,value in ((19,-1.),(19,999.),(19+40+8,999.)):
        bad=bytearray(data);struct.pack_into("!d",bad,offset,value)
        with pytest.raises(ValueError):decode_polynomial(bytes(bad))


def test_joint_count_and_phase_identity_are_exact_at_sender():
    path=moving_path()
    with pytest.raises(ValueError):encode_polynomial(replace(path,axes=path.axes[:6]))
    class Impostor(PolynomialPhase):pass
    phases=list(path.axes[0]);phases[0]=Impostor(**vars(phases[0]))
    with pytest.raises(ValueError):encode_polynomial(replace(path,axes=(tuple(phases),)+path.axes[1:]))


def test_production_coefficient_commit_and_following_reference_context():
    r,intent=rig();path=due(r,intent,.15)
    payload=r.pending["left"].result.payload
    encoded=encode_polynomial(payload.pop("path"));payload["path_bytes"]=encoded
    pending_result(r);r._commit_due(START)
    assert r.stats["commits"]==1 and r._reference_paths["left"][1] == encoded
    ref=r.references["left"]
    context=ReferenceContext(ref.mode,ref.state,ref.elapsed,ref.deadline_ns,encoded,None)
    expected=future_path(ref,.01,START);actual=context_forecast(context,.01,START,ref.profile)
    assert actual.to_dict()==expected.to_dict()


def test_coefficient_decode_runs_independent_validation_before_any_commit():
    r,intent=rig();due(r,intent)
    payload=r.pending["left"].result.payload
    bad=bytearray(encode_polynomial(payload.pop("path")));struct.pack_into("!d",bad,19+8,math.nan)
    payload["path_bytes"]=bytes(bad)
    pending_result(r);r._commit_due(START)
    assert r.stats["commits"]==0 and r.stats["rejected_results"]==1
    assert r.trace.events[-1]["reason"]=="invalid_polynomial_coefficients"


def test_duplicate_path_representations_cannot_diverge():
    r,intent=rig();due(r,intent)
    payload=r.pending["left"].result.payload;payload["path_bytes"]=encode_polynomial(payload["path"])
    pending_result(r);r._commit_due(START)
    assert r.stats["commits"]==0 and r.trace.events[-1]["reason"]=="invalid_polynomial_coefficients"
