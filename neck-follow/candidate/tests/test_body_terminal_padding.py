"""Saved interrupted-park tail must use the existing polynomial rest contract."""
from pathlib import Path
import json
import numpy as np
import pytest
from teleop_v2.body_groups import GroupProfile,finite_interval
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT
from teleop_v2.motion import JointState,MotionGenerator,PolynomialPhase,PolynomialTrajectory

def test_original_park72_solver_tail_pads_without_changing_the_moving_prefix():
    f=json.loads((Path(__file__).parent/'fixtures/body-terminal-park276-v1.json').read_text())
    profile=GroupProfile(BodyMotionProfile.load(PROJECT/'profiles/body-motion-owner40-v070-prospective.json'),'right')
    state=JointState.create(f['position'],f['velocity'],f['acceleration'])
    original=MotionGenerator(profile).propose(state,f['goal']).export()
    end=original.sample(original.duration)
    assert 1e-12<max(abs(end.acceleration))<1e-9
    assert original.duration==pytest.approx(.006531920621508578,abs=1e-15)
    padded=finite_interval(original,f['horizon_s'])
    assert padded.duration==f['horizon_s']
    for t in np.linspace(0.,original.duration,101,endpoint=False):
        a,b=original.sample(float(t)),padded.sample(float(t))
        for field in('position','velocity','acceleration'):
            assert np.array_equal(getattr(a,field),getattr(b,field))
    last=padded.sample(padded.duration)
    assert np.array_equal(last.position,end.position)
    assert np.all(last.velocity==0)and np.all(last.acceleration==0)
    assert max(abs(end.velocity))/.002<1e-8
    assert max(abs(end.acceleration))/.002<1e-6

@pytest.mark.parametrize('velocity,acceleration',[(1e-6,0.),(0.,1e-6),(.1,0.),(0.,.1)])
def test_a_genuinely_moving_endpoint_cannot_be_padded_as_rest(velocity,acceleration):
    p=PolynomialTrajectory(.01,((PolynomialPhase(.01,0.,velocity,acceleration,0.),),))
    with pytest.raises(ValueError):finite_interval(p,.2)

def test_clipping_a_long_moving_curve_retains_its_nonzero_endpoint():
    p=PolynomialTrajectory(1.,((PolynomialPhase(1.,0.,.1,0.,0.),),))
    short=finite_interval(p,.04)
    assert short.duration==.04
    assert short.sample(.04).velocity[0]==.1
