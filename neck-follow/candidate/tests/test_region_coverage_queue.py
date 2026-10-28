"""Retain latest required geometry through bounded expansion fallback; no authority."""
from dataclasses import replace
from unittest.mock import patch
import numpy as np
import pytest
from test_region_cache import fixture,request,result
from test_simple_body_runtime import configuration
from test_region_runtime_real import real_setup
from teleop_v2.region_cache import RegionCache,RegionBuilder,RegionRequest,builder_identity


def contained_new_required(c,q,n):
    return RegionRequest(n,c.context,q-.09,q+.09,q+.05-.004,q+.05+.004)


def test_inflight_optional_bounds_cannot_discard_new_required_domain():
    c,cert,q,ctx=fixture();old=request(c,q,1)
    assert c.queue(old);assert c.next_request()is old
    newest=contained_new_required(c,q,2)
    assert c.queue(newest)
    assert c.counts["pending"]==1 and c.next_request()is None
    built=result(c,old)
    built=replace(built,centre=(old.required_lower+old.required_upper)/2,
        radius=(old.required_upper-old.required_lower)/2)
    c.install(built)
    assert not c.covers_domain(newest.required_lower,newest.required_upper)
    assert c.next_request()is newest


def test_successful_full_domain_consumes_retained_latest_without_extra_work():
    c,cert,q,ctx=fixture();old=request(c,q,1)
    assert c.queue(old);assert c.next_request()is old
    assert c.queue(contained_new_required(c,q,2))
    c.install(result(c,old))
    assert c.next_request()is None and c.counts["pending"]==0
    assert c.counts["cells"]==1


def test_pending_optional_bounds_preserve_only_latest_uncovered_required_domain():
    c,cert,q,ctx=fixture();old=request(c,q,1)
    assert c.queue(old)
    newest=contained_new_required(c,q,2);assert c.queue(newest)
    assert c.counts["pending"]==1 and c.counts["superseded"]==1
    assert c.next_request()is newest


def test_equal_required_domain_keeps_existing_coalescing():
    c,cert,q,ctx=fixture();old=request(c,q,1)
    assert c.queue(old);assert c.next_request()is old
    assert not c.queue(request(c,q,2))
    assert c.counts["pending"]==0 and c.counts["inflight"]==1


def test_real_native_minimum_fallback_retains_and_proves_later_head_domain(real_setup):
    s=real_setup;cache=RegionCache(s.certificate,expected_builder_identity=builder_identity(s.context))
    builder=RegionBuilder(s.geometry,s.profile,s.certificate.origin_qpos,s.context,expected_context=s.context)
    low=s.state.position-s.profile.tracking_error-1e-5
    high=s.state.position+s.profile.tracking_error+1e-5
    pad=np.r_[np.full(14,.01),.03,.03,.0005,.02,.02,.02]
    old=RegionRequest(1,s.context,low-pad,high+pad,low,high)
    next_low=low.copy();next_high=high.copy();next_low[14]+=.015;next_high[14]+=.015
    newest=RegionRequest(2,s.context,old.lower,old.upper,next_low,next_high)
    assert cache.queue(old);cache.next_request();assert cache.queue(newest)
    native=s.geometry.box;calls=[]
    def force_optional_refusal(origin,centre,radius,*,deadline_ns):
        calls.append((centre,radius))
        if len(calls)<=2:
            return dict(accepted=False,margin_m=-float("inf"),queries=0,
                partition=dict(cells=0,exhausted=True,backend="native-full-cartesian-twenty-axis-factorized-pairs-v1"))
        return native(origin,centre,radius,deadline_ns=deadline_ns)
    with patch.object(s.geometry,"box",side_effect=force_optional_refusal):built=builder.build(old)
    assert built.reason=="native_full_cell_proved" and len(calls)==3
    cache.install(built);cache.drain_events()
    assert not cache.covers_domain(next_low,next_high)
    assert cache.next_request()is newest
    built=builder.build(newest)
    assert built.reason=="native_full_cell_proved"
    cache.install(built)
    assert cache.covers_domain(next_low,next_high)
    assert cache.counts["cells"]==2 and cache.counts["inflight"]==0


@pytest.mark.parametrize("terminal",("refused","cancelled"))
def test_terminal_inflight_preserves_latest_work_and_pinned_brake(terminal):
    c,cert,q,ctx=fixture();seed=request(c,q,1)
    assert c.queue(seed);c.next_request();pinned=c.install(result(c,seed))
    assert c.contains(q,q,cert.tracking_error)[0]==pinned
    old=request(c,q+.3,2);assert c.queue(old);assert c.next_request()is old
    newest=contained_new_required(c,q+.3,3);assert c.queue(newest)
    if terminal=="refused":
        built=replace(result(c,old),centre=None,radius=None,reason="native_slice_or_geometry_refused")
        assert c.install(built)is None
    else:c.cancel_inflight(old.identity,"worker_deadline")
    assert c.next_request()is newest
    assert c.contains(q,q,cert.tracking_error)[0]==pinned
    assert c.counts["cells"]==1 and c.counts["refused"]==1


def test_many_contained_advancing_requirements_keep_one_latest_without_backlog():
    c,cert,q,ctx=fixture();old=request(c,q,1)
    assert c.queue(old);assert c.next_request()is old
    for serial in range(2,1002):
        centre=q+.01+(serial-2)*.00005
        newest=RegionRequest(serial,ctx,q-.09,q+.09,centre-.004,centre+.004)
        assert c.queue(newest)
        assert c.counts["pending"]==1 and c.counts["inflight"]==1
    c.cancel_inflight(old.identity,"worker_deadline")
    assert c.next_request()is newest
    assert c.counts["pending"]==0 and c.counts["superseded"]==999
