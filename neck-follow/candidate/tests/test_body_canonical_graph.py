"""Canonical admission keeps strict bytes, continuity and method-injection refusal."""
from dataclasses import replace
import math
import numpy as np,pytest
from teleop_v2.body_polynomial_codec import encode,canonicalize,canonical_phase_prefix,exact_phase_prefix
from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase
from test_body_polynomial_codec import path


@pytest.mark.parametrize('axes',(1,2,3,7,20))
def test_one_canonical_validation_retains_exact_bytes_and_sampled_states(axes):
    original=path(axes);raw,copy=canonicalize(original)
    assert raw==encode(original)==encode(copy)
    assert copy is not original and copy.axes[0][0]is not original.axes[0][0]
    for t in(0.,.001,.015,.03):
        for name in('position','velocity','acceleration'):
            assert np.array_equal(getattr(original.sample(t),name),getattr(copy.sample(t),name))
    assert canonical_phase_prefix(copy,copy)==exact_phase_prefix(copy,copy)


@pytest.mark.parametrize('target',('path','phase'))
def test_canonicalizing_never_executes_an_injected_instance_method(target):
    original=path(20);called=[];instance=original if target=='path'else original.axes[0][0]
    object.__setattr__(instance,'sample',lambda *args:called.append(True))
    with pytest.raises(ValueError):canonicalize(original)
    assert not called


@pytest.mark.parametrize('bad',('join','duration','negative_phase','nonfinite','mutable_axes','wrong_dimension'))
def test_canonicalizing_and_legacy_encoding_both_reject_invalid_owned_graphs(bad):
    original=path(7)
    if bad=='join':
        object.__setattr__(original,'duration',.06)
        object.__setattr__(original,'axes',tuple((a[0],replace(a[0],position=a[0].position+1))for a in original.axes))
    elif bad=='duration':object.__setattr__(original,'duration',.04)
    elif bad=='negative_phase':object.__setattr__(original.axes[0][0],'duration',-.03)
    elif bad=='nonfinite':object.__setattr__(original.axes[0][0],'jerk',math.inf)
    elif bad=='mutable_axes':object.__setattr__(original,'axes',list(original.axes))
    else:object.__setattr__(original,'axes',original.axes*2)
    with pytest.raises(ValueError):canonicalize(original)
    with pytest.raises(ValueError):encode(original)


def test_canonical_prefix_still_binds_every_executable_coefficient_and_float_bits():
    _,whole=canonicalize(path(7));_,same=canonicalize(path(7))
    assert canonical_phase_prefix(whole,same)
    changed=PolynomialTrajectory(same.duration,tuple((replace(a[0],position=a[0].position+.0001),)for a in same.axes))
    _,different=canonicalize(changed)
    assert not canonical_phase_prefix(whole,different)
    assert not exact_phase_prefix(whole,different)
