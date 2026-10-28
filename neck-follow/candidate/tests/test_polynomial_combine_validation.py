"""Combined graphs preserve exact padding and independently validate every phase."""
import pickle
import numpy as np
import pytest
from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase

def path(duration,values):
    return PolynomialTrajectory(duration,tuple((PolynomialPhase(duration,q,0.,0.,0.),)for q in values))

@pytest.mark.parametrize('durations',[(0.,.04,.15),(.08,.08,.08),(.01,.2,0.)])
def test_combination_matches_original_padding_coefficients_and_samples_exactly(durations):
    paths=tuple(path(t,values)for t,values in zip(durations,[(.1,),(.2,.3),tuple(np.arange(7)*.01)]))
    before=pickle.dumps(paths,protocol=5);duration=max(durations)
    expected=PolynomialTrajectory(duration,tuple(axis for p in paths for axis in p.pad_to(duration).axes))
    result=PolynomialTrajectory.combine(*paths)
    assert result.to_dict()==expected.to_dict()
    for t in np.linspace(0.,duration,51):
        actual,wanted=result.sample(float(t)),expected.sample(float(t))
        for field in('position','velocity','acceleration'):
            assert np.array_equal(getattr(actual,field),getattr(wanted,field))
    assert pickle.dumps(paths,protocol=5)==before

def test_shorter_nonrest_endpoint_is_still_refused():
    moving=PolynomialTrajectory(.04,((PolynomialPhase(.04,0.,.1,0.,0.),),))
    with pytest.raises(ValueError,match='Only rest endpoints'):
        PolynomialTrajectory.combine(moving,path(.08,(0.,)))

@pytest.mark.parametrize('mutation',['nonfinite','discontinuous','phase_count','duration'])
def test_combination_final_validation_rejects_malformed_equal_duration_graph(mutation):
    good=path(.08,(0.,));bad=object.__new__(PolynomialTrajectory)
    object.__setattr__(bad,'duration',.08)
    axes=((PolynomialPhase(.08,float('nan'),0.,0.,0.),),)
    if mutation=='discontinuous':axes=((PolynomialPhase(.04,0.,0.,0.,0.),PolynomialPhase(.04,.1,0.,0.,0.)),)
    if mutation=='phase_count':axes=(tuple(PolynomialPhase(.08/33,0.,0.,0.,0.)for _ in range(33)),)
    if mutation=='duration':axes=((PolynomialPhase(.07,0.,0.,0.,0.),),)
    object.__setattr__(bad,'axes',axes)
    with pytest.raises(ValueError):
        PolynomialTrajectory.combine(good,bad)
