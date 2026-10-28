"""Actual production brake sampler against the sealed native15 implementation."""
import sys
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"qualification"))
from qualify_brake_sampling_cost import load_sealed_baseline
from teleop_v2.model import PROJECT, SimulationProfile
from teleop_v2.motion import BrakeTrajectory as ScalarBrake, JointState

BrakeTrajectory=load_sealed_baseline(PROJECT/"evidence/runtime-native-20261016-rate15")


def test_sealed_baseline_loader_never_adds_bytecode_even_when_enabled(tmp_path, monkeypatch):
    relative = "source/src/teleop_v2/motion.py"
    source = b"from dataclasses import dataclass\n@dataclass\nclass BrakeTrajectory:\n    value: int = 7\n"
    path = tmp_path/relative
    path.parent.mkdir(parents=True)
    path.write_bytes(source)
    (tmp_path/"integrity.json").write_text(json.dumps({"files":{relative:hashlib.sha256(source).hexdigest()}}))
    before = {str(p.relative_to(tmp_path)):p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}
    monkeypatch.setattr(sys,"dont_write_bytecode",False)
    monkeypatch.setitem(sys.modules,BrakeTrajectory.__module__,sys.modules[BrakeTrajectory.__module__])
    assert load_sealed_baseline(tmp_path)().value == 7
    after = {str(p.relative_to(tmp_path)):p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}
    assert after == before
    assert not any(p.name == "__pycache__" for p in tmp_path.rglob("*"))


def test_sealed_baseline_loader_rejects_changed_bytes_before_execution(tmp_path):
    relative = "source/src/teleop_v2/motion.py"
    path = tmp_path/relative
    path.parent.mkdir(parents=True)
    path.write_text("raise AssertionError('must not execute')\n")
    (tmp_path/"integrity.json").write_text(json.dumps({"files":{relative:"0"*64}}))
    with pytest.raises(ValueError,match="sealed_baseline_source_mismatch"):
        load_sealed_baseline(tmp_path)


def instances():
    profile=SimulationProfile.load().for_side("left")
    state=JointState.create(np.linspace(-.3,.3,7),np.linspace(-.03,.03,7),np.linspace(-.2,.2,7))
    return BrakeTrajectory(state,profile),ScalarBrake(state,profile)


def compare(old,new,t,atol=1e-12):
    results=[]
    for value in (old,new):
        try:results.append(value.sample(t))
        except Exception as error:results.append(type(error))
    if isinstance(results[0],type):
        assert results[0] is results[1]
        return
    assert not isinstance(results[1],type)
    for name in ("position","velocity","acceleration"):
        np.testing.assert_allclose(getattr(results[0],name),getattr(results[1],name),atol=atol,rtol=0.)


@pytest.mark.parametrize("elapsed",(-np.inf,np.nan,np.inf,-1.,0.,1e-30,.03,1e300))
def test_elapsed_domain_and_exact_stop(elapsed):
    old,new=instances();compare(old,new,elapsed)
    if np.isfinite(elapsed) and elapsed>=old.duration:
        assert np.all(new.sample(elapsed).velocity==0.)
        assert np.all(new.sample(elapsed).acceleration==0.)


@pytest.mark.parametrize("dtype",(np.float32,np.float64,np.longdouble))
@pytest.mark.parametrize("field",("position","velocity","acceleration"))
def test_mutated_initial_state_preserves_dtype_rounding(dtype,field):
    old,new=instances()
    for brake in (old,new):
        object.__setattr__(brake.initial,field,getattr(brake.initial,field).astype(dtype))
        getattr(brake.initial,field)[1]+=.001
    for t in (-.01,.03,.15,.5):compare(old,new,t,atol=1e-12 if dtype==np.float64 else 0.)


@pytest.mark.parametrize("field",("position","velocity","acceleration"))
@pytest.mark.parametrize("value",(np.nan,np.inf,-np.inf))
def test_mutated_nonfinite_initial_rejects(field,value):
    old,new=instances()
    for brake in (old,new):getattr(brake.initial,field)[1]=value
    with np.errstate(invalid="ignore"):
        compare(old,new,.03)


@pytest.mark.parametrize("dtype",(float,np.float64,np.longdouble))
def test_current_phase_mutation_is_observed_with_exact_dtype_fallback(dtype):
    old,new=instances()
    for brake in (old,new):
        axis=list(brake.phases[1]);duration,jerk=axis[0]
        axis[0]=(dtype(duration),dtype(jerk*.9));brake.phases[1]=tuple(axis)
    for t in (0.,.03,.3):compare(old,new,t,atol=1e-12 if dtype!=np.longdouble else 0.)


def test_result_arrays_are_independent_and_no_initial_alias():
    old,new=instances();first=new.sample(.03);expected=new.sample(.03)
    first.position[:]=99;first.velocity[:]=99;first.acceleration[:]=99
    for name in ("position","velocity","acceleration"):
        np.testing.assert_array_equal(getattr(new.sample(.03),name),getattr(expected,name))
    compare(old,new,.03)


def test_phase_boundaries_random_full_stops_and_original_caps():
    profile=SimulationProfile.load().for_side("left")
    rng=np.random.default_rng(16102026)
    for _ in range(30):
        state=JointState.create(np.linspace(-.3,.3,7),rng.uniform(-.075,.075,7),rng.uniform(-.75,.75,7))
        old,new=BrakeTrajectory(state,profile),ScalarBrake(state,profile)
        boundaries={0.,old.duration,*[float(t) for phases in old.phases for t in np.cumsum([d for d,_ in phases])]}
        times=sorted({*np.linspace(0,old.duration,101),*[t+delta for t in boundaries for delta in (-1e-12,0.,1e-12)]})
        for t in times:
            compare(old,new,float(t))
            sample=new.sample(float(t))
            assert np.max(abs(sample.position-state.position)-new.envelope_travel)<=1e-12
            assert np.max(abs(sample.velocity)-profile.values("velocity_rad_s"))<=1e-12
            assert np.max(abs(sample.acceleration)-profile.values("acceleration_rad_s2"))<=1e-12
        assert new.export().to_dict()==old.export().to_dict()
        final=new.sample(old.duration+.01)
        assert np.all(final.velocity==0.) and np.all(final.acceleration==0.)
