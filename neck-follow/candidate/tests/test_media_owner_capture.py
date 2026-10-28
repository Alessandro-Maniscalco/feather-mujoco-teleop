from types import SimpleNamespace
import numpy as np
import pytest
from test_native_route_revision import route
import native_route

@pytest.mark.parametrize('period,count',[(None,10),(30_000_000,11)])
def test_declared_media_sampling_preserves_actual_observation_times_and_never_repeats(monkeypatch,period,count):
    initialize=native_route.NativeRoute._initialize
    def selected(self,runtime):
        if period is not None:runtime.profile.raw['operator_capture_interval_ns']=period
        initialize(self,runtime)
    monkeypatch.setattr(native_route.NativeRoute,'_initialize',selected)
    r=route(monkeypatch,period_ns=30_000_000)
    observation=SimpleNamespace(sample_ns=100,model_identity='model',qpos=np.zeros(2),qvel=np.zeros(2),simulation_time_s=1.,wrists={s:(np.zeros(3),np.eye(3))for s in ('left','right')})
    r.runtime.last_observation=observation
    for i in range(11):
        observation.sample_ns=100+i*30_000_000
        r.poll(observation.sample_ns)
        r.poll(observation.sample_ns)
    assert len(r.render.offered)==count
    sources=[s.source.original for s in r.render.offered]
    assert len(set(sources))==count and all(s in [100+i*30_000_000 for i in range(11)]for s in sources)
    assert sources==sorted(sources)

@pytest.mark.parametrize('value',[True,0,20_000_000,30_000_000.0])
def test_invalid_capture_policy_refuses_before_starting_data_owners(monkeypatch,value):
    initialize=native_route.NativeRoute._initialize
    def selected(self,runtime):
        runtime.profile.raw['operator_capture_interval_ns']=value
        initialize(self,runtime)
    monkeypatch.setattr(native_route.NativeRoute,'_initialize',selected)
    with pytest.raises(ValueError,match='explicit_media_capture_interval_required'):route(monkeypatch,period_ns=30_000_000)
