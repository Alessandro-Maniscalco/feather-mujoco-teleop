"""Native refusal evidence remains bounded JSON and cannot install cells."""
from unittest.mock import patch
import json, math
import numpy as np
import pytest
from test_simple_body_runtime import configuration
from test_region_runtime_real import real_setup
from teleop_v2.region_cache import RegionBuilder, RegionRequest, RegionBuildResult, RegionCache, builder_identity

@pytest.mark.parametrize("margin", [-math.inf, math.inf, math.nan])
def test_nonfinite_native_refusal_is_explicit_serializable_and_consumes_only_request(real_setup, margin):
    s=real_setup
    builder=RegionBuilder(s.geometry,s.profile,s.certificate.origin_qpos,s.context,expected_context=s.context)
    low=s.state.position-.00001;high=s.state.position+.00001
    request=RegionRequest(17,s.context,low-.01,high+.01,low,high)
    witness=dict(accepted=False,margin_m=margin,queries=7,partition=dict(exhausted=True,backend="native-full-cartesian-twenty-axis-factorized-pairs-v1"))
    with patch.object(s.geometry,"box",return_value=witness):
        result=builder.build(request)
    decoded=RegionBuildResult.from_dict(json.loads(json.dumps(result.to_dict(),allow_nan=False)))
    assert decoded.reason=="native_slice_or_geometry_refused"
    assert decoded.centre is None and decoded.radius is None
    assert decoded.native_witness["margin_m"] is None
    assert decoded.native_witness["native_margin_nonfinite"]==repr(margin)
    assert decoded.native_witness["partition"]["exhausted"] is True
    assert math.isnan(witness["margin_m"]) if math.isnan(margin) else witness["margin_m"]==margin
    cache=RegionCache(s.certificate,expected_builder_identity=builder_identity(s.context))
    assert cache.queue(request);assert cache.next_request() is request
    assert cache.install(decoded) is None
    assert cache.counts["cells"]==0 and cache.counts["inflight"]==0 and cache.counts["refused"]==1

@pytest.mark.parametrize("margin", [-math.inf, math.inf, math.nan])
def test_nonfinite_accepted_native_witness_cannot_be_normalized_into_proof(real_setup, margin):
    s=real_setup
    builder=RegionBuilder(s.geometry,s.profile,s.certificate.origin_qpos,s.context,expected_context=s.context)
    low=s.state.position-.00001;high=s.state.position+.00001
    request=RegionRequest(18,s.context,low-.01,high+.01,low,high)
    with patch.object(s.geometry,"box",return_value=dict(accepted=True,margin_m=margin)):
        with pytest.raises(ValueError):builder.build(request)


def refused_geometry_factory(configuration, context, origin):
    from teleop_v2.qualified_region import GuardContext,guard_context
    plant=configuration.plant();geometry=configuration.geometry(plant.model)
    selected=GuardContext(**context);assert selected==guard_context(configuration,plant,geometry)
    builder=RegionBuilder(geometry,plant.limits,origin,selected,expected_context=selected)
    geometry.box=lambda *a,**kw:dict(accepted=False,margin_m=-math.inf,queries=3,
        partition=dict(exhausted=True,backend="native-full-cartesian-twenty-axis-factorized-pairs-v1"))
    return lambda payload:builder.build(RegionRequest.from_dict(payload["request"])).to_dict()


def test_owned_worker_returns_refusal_payload_instead_of_serialization_error(real_setup):
    import time
    from teleop_v2.workers import LatestWorker,Job
    s=real_setup
    worker=LatestWorker(refused_geometry_factory,s.configuration,s.context.to_dict(),tuple(s.certificate.origin_qpos),name="private-native-refusal-transport")
    try:
        assert worker.ready.wait(10)
        low=s.state.position-.00001;high=s.state.position+.00001
        request=RegionRequest(19,s.context,low-.01,high+.01,low,high)
        submitted=time.monotonic_ns();job=Job("region:refusal-transport",submitted+40_000_000,dict(request=request.to_dict()))
        assert worker.submit(job)
        end=time.monotonic()+1.;deferred=None
        while deferred is None and time.monotonic()<end:
            deferred=worker.poll_deferred()
            if deferred is None:time.sleep(.001)
        assert deferred is not None
        result=deferred.materialize()
        assert result.error is None
        assert submitted<=result.started_ns<=result.finished_ns<job.deadline_ns
        refused=RegionBuildResult.from_dict(result.payload)
        assert refused.request_identity==request.identity and refused.centre is None
        assert refused.native_witness["margin_m"] is None
        assert refused.native_witness["native_margin_nonfinite"]=="-inf"
    finally:worker.close()
