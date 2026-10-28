"""Bounded complete-body/group coefficients, independent of legacy TPP1."""
import math,struct
import numpy as np
import pytest
from teleop_v2.body_polynomial_codec import encode,decode,HEADER,MAGIC,MAX_BYTES
from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase


def path(n):
    return PolynomialTrajectory(.03,tuple((PolynomialPhase(.03,float(i),.2,-.1,.5),)for i in range(n)))


@pytest.mark.parametrize('n',[1,2,3,7,20])
def test_all_supported_dimensions_have_exact_owned_coefficient_roundtrip(n):
    original=path(n);raw=encode(original);actual=decode(raw)
    assert len(raw)<=MAX_BYTES and encode(actual)==raw
    for t in (0.,.001,.015,.03):
        a,b=original.sample(t),actual.sample(t)
        for name in ('position','velocity','acceleration'):assert np.array_equal(getattr(a,name),getattr(b,name))


@pytest.mark.parametrize('bad',['truncated','suffix','magic','axes','count','duration','coefficient','oversize','mutable'])
def test_bad_binary_cannot_supply_a_body_polynomial(bad):
    raw=encode(path(20))
    if bad=='truncated':raw=raw[:-1]
    elif bad=='suffix':raw+=b'x'
    elif bad=='magic':raw=b'TPP1'+raw[4:]
    elif bad=='axes':raw=raw[:4]+bytes([255])+raw[5:]
    elif bad=='count':raw=raw[:HEADER.size]+bytes([0])+raw[HEADER.size+1:]
    elif bad=='duration':raw=HEADER.pack(MAGIC,20,math.nan)+raw[HEADER.size:]
    elif bad=='coefficient':
        at=HEADER.size+20+8;raw=raw[:at]+struct.pack('!d',math.inf)+raw[at+8:]
    elif bad=='oversize':raw=b'x'*(MAX_BYTES+1)
    elif bad=='mutable':raw=bytearray(raw)
    with pytest.raises(ValueError):decode(raw)


@pytest.mark.parametrize('target',['path','phase'])
def test_instance_method_shadow_is_rejected_without_execution(target):
    original=path(20);called=[]
    instance=original if target=='path'else original.axes[0][0]
    object.__setattr__(instance,'sample',lambda *args:called.append(True))
    with pytest.raises(ValueError):encode(original)
    assert not called


def test_old_seven_axis_bytes_remain_a_separate_unchanged_format():
    from teleop_v2.polynomial_codec import encode_polynomial,decode_polynomial
    original=path(7);old=encode_polynomial(original)
    assert old[:4]==b'TPP1' and encode(original)[:4]==b'TBP2'
    assert encode_polynomial(decode_polynomial(old))==old
    with pytest.raises(ValueError):decode(old)
    with pytest.raises(ValueError):encode(path(14))


@pytest.mark.parametrize('case',[0,1])
def test_exact_actual_prefix_refusals_bind_original_coefficients_without_slicing_fragments(case):
    import json
    from teleop_v2.model import PROJECT
    from teleop_v2.body_polynomial_codec import exact_phase_prefix
    data=json.loads((PROJECT.parents[1]/'qualification/evidence/control-extension-20261019/prefix-exact-replay-v1.json').read_text())
    actual=data['results'][case];difference=actual['differences'][0]
    ordinary=PolynomialTrajectory(actual['ordinary_duration'],
        (tuple(PolynomialPhase(*phase)for phase in difference['sliced_ordinary_phases']),))
    whole=PolynomialTrajectory(actual['ordinary_duration'],
        (tuple(PolynomialPhase(*phase)for phase in difference['sliced_own_phases']),))
    assert actual['structural_encoding_equal'] and not actual['same_slice_encoding']
    assert exact_phase_prefix(whole,ordinary)
    assert len(whole.axes[0])==len(ordinary.axes[0])+1
    assert whole.axes[0][-1].duration<1e-15  # Actual recorded fragment, not a tolerance change.
    # Changing an original executable coefficient still breaks exact lineage.
    from dataclasses import replace
    changed=PolynomialTrajectory(ordinary.duration,
        (tuple(replace(phase,position=phase.position+.0001)for phase in ordinary.axes[0]),))
    assert not exact_phase_prefix(whole,changed)
