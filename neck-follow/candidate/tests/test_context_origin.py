"""Origin-only worker prediction preserves expiry and descriptor admission."""
from dataclasses import replace
import math

import numpy as np
import pytest

from teleop_v2.motion import JointState
from teleop_v2.polynomial_codec import encode_polynomial
from teleop_v2.runtime import ReferenceContext, context_forecast, context_state
from test_candidate_runtime import START, due, rig


def descriptor(mode,remaining_ns):
    r,intent=rig();path=due(r,intent,.15)
    ref=r.references['left'];ref.commit(path,START+remaining_ns)
    ref.elapsed=.023;ref.state=path.sample(ref.elapsed)
    r._reference_paths['left']=(path,encode_polynomial(path))
    if mode=='braking':ref.brake()
    elif mode=='hold':ref.mode='hold';ref.path=None;ref.state=JointState.create(ref.state.position)
    return r._reference_context('left'),ref.profile


@pytest.mark.parametrize('mode',('hold','pursuit','braking'))
@pytest.mark.parametrize('remaining_ns',(0,1,5_000_000,80_000_000,900_000_000))
def test_origin_only_prediction_retains_original_submission_and_expiry(mode,remaining_ns):
    context,profile=descriptor(mode,remaining_ns)
    for delay in (0.,1e-9,.001,.005,.01,.079,.08,.2,1.):
        expected=context_forecast(context,delay,START,profile).sample(0.)
        actual=context_state(context,delay,START,profile)
        for field in ('position','velocity','acceleration'):
            np.testing.assert_allclose(getattr(actual,field),getattr(expected,field),atol=1e-12,rtol=0)
    # Prediction is entirely tied to submission time, independent of receipt.
    assert context.deadline_ns==START+remaining_ns or mode=='braking'


@pytest.mark.parametrize('mutation',('kind','mode','elapsed_negative','elapsed_nan','elapsed_inf',
    'position','velocity','acceleration','unknown_path','hold_with_path','brake_with_path'))
def test_both_helpers_apply_identical_descriptor_rejection(mutation):
    context,profile=descriptor('pursuit',80_000_000)
    if mutation=='kind':context=vars(context)
    elif mutation=='mode':context=replace(context,mode='unknown')
    elif mutation=='elapsed_negative':context=replace(context,elapsed_s=-1.)
    elif mutation=='elapsed_nan':context=replace(context,elapsed_s=math.nan)
    elif mutation=='elapsed_inf':context=replace(context,elapsed_s=math.inf)
    elif mutation in ('position','velocity','acceleration'):
        changed=getattr(context.state,mutation).copy();changed[0]+=.01
        context=replace(context,state=replace(context.state,**{mutation:changed}))
    elif mutation=='unknown_path':context=replace(context,path_bytes=b'TPP1invalid')
    elif mutation=='hold_with_path':context=replace(context,mode='hold')
    else:context=replace(context,mode='braking')
    for fn in (context_forecast,context_state):
        with pytest.raises(ValueError):fn(context,.01,START,profile)


@pytest.mark.parametrize('delay',(-1.,math.nan,math.inf,-math.inf))
def test_origin_delay_is_finite_nonnegative_even_while_held(delay):
    context,profile=descriptor('hold',0)
    with pytest.raises(ValueError):context_state(context,delay,START,profile)
