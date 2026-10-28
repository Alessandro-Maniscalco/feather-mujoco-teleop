from dataclasses import replace
import numpy as np
import pytest
from region_guard_fixture import objects
from teleop_v2.region_cache import RegionRequest,RegionBuildResult,RegionCache,builder_identity

def fixture(cap=2):
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002);c=RegionCache(cert,expected_builder_identity=builder_identity(ctx),max_cells=cap);return c,cert,q,ctx

def request(c,q,n):return RegionRequest(n,c.context,q-.1,q+.1,q-.004,q+.004)
def result(c,r):
 witness=dict(accepted=True,margin_m=1e-8,queries=1,partition=dict(cells=1,exhausted=False,backend='native-full-cartesian-twenty-axis-factorized-pairs-v1'),model=c.context.model,geometry=c.context.geometry,pairs=c.pair_identity,scope='SYNTHETIC UNIT PROTOCOL ONLY; not a geometry qualification.')
 return RegionBuildResult(r.identity,c.builder_identity,c.context,(r.lower+r.upper)/2,(r.upper-r.lower)/2,witness,'native_full_cell_proved',1)

def test_exact_plain_ipc_roundtrip_and_unknown_fields_refused():
 c,cert,q,ctx=fixture();r=request(c,q,1);assert RegionRequest.from_dict(r.to_dict()).identity==r.identity;x=result(c,r);assert RegionBuildResult.from_dict(x.to_dict()).to_dict()==x.to_dict()
 for cls,v in((RegionRequest,r.to_dict()),(RegionBuildResult,x.to_dict())):
  v['foreign']=True
  with pytest.raises(ValueError):cls.from_dict(v)

def test_one_inflight_one_latest_and_strict_monotonicity():
 c,cert,q,ctx=fixture();a=request(c,q,1);c.queue(a);assert c.next_request()is a
 c.queue(request(c,q+.3,2));c.queue(request(c,q+.6,3));assert c.next_request()is None;assert c.counts['superseded']==1
 with pytest.raises(ValueError):c.queue(request(c,q,2))
 c.install(result(c,a));assert c.next_request().request_id==3

@pytest.mark.parametrize('kind',['foreign','context','pairs','margin','accepted','partial','domain'])
def test_foreign_corrupt_or_partial_cell_does_not_import(kind):
 c,cert,q,ctx=fixture();r=request(c,q,1);c.queue(r);c.next_request();x=result(c,r);v=x.to_dict()
 if kind=='foreign':v['builder_identity']='0'*64
 elif kind=='context':v['context']['scene']='0'*64
 elif kind=='pairs':v['native_witness']['pairs']='0'*64
 elif kind=='margin':v['native_witness']['margin_m']=-1e-8
 elif kind=='accepted':v['native_witness']['accepted']=1
 elif kind=='partial':v['native_witness']['partition']['exhausted']=True
 else:v['radius'][0]=.00001
 with pytest.raises(ValueError):c.install(RegionBuildResult.from_dict(v))
 assert c.counts['cells']==0 and c.counts['inflight']==1

def test_lru_never_evicts_current_brake_cell_and_ids_never_reused():
 c,cert,q,ctx=fixture();ids=[]
 for n in range(1,7):
  x=q.copy();x[0]+=(n-1)*.3;r=request(c,x,n);c.queue(r);c.next_request();ids.append(c.install(result(c,r)))
  if n==1:assert c.contains(q,q,cert.tracking_error)[0]==ids[0]
 assert c.counts['cells']==2 and c.contains(q,q,cert.tracking_error)[0]==ids[0]
 assert ids==sorted(set(ids));assert len(c.drain_events())==6

def test_cancel_and_invalidation_keep_old_supported_brake_geometry():
 c,cert,q,ctx=fixture();r=request(c,q,1);c.queue(r);c.next_request();c.install(result(c,r));r=request(c,q+.3,2);c.queue(r);c.next_request()
 with pytest.raises(ValueError):c.cancel_inflight('0'*64,'death')
 c.cancel_inflight(r.identity,'death');assert c.counts['cells']==1
 c.invalidate();assert c.contains(q,q,cert.tracking_error)is not None
 with pytest.raises(ValueError):c.queue(request(c,q,3))
 assert c.next_request()is None


def test_proven_domain_and_inflight_domain_reuse_avoid_reproving():
 c,cert,q,ctx=fixture();r=request(c,q,1);assert c.queue(r);c.next_request();assert not c.queue(request(c,q,2));c.install(result(c,r));assert not c.queue(request(c,q,3));assert c.counts['cells']==1

def test_invalidation_fences_ordinary_but_retains_existing_brake():
 from teleop_v2.region_stopping_guard import RegionGuard
 from region_guard_fixture import call
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002);c=RegionCache(cert,expected_builder_identity=builder_identity(ctx));g=RegionGuard(cert,p,w,expected_context=ctx,region_cache=c);c.invalidate();d=call(g,s,wheel,origin,ctx)
 assert not d.accepted and d.brake_valid and d.reason=='ordinary_region_cache_invalidated'
 assert call(g,s,wheel,origin,ctx,mode='brake').accepted


def test_cached_local_head_boundary_does_not_blame_distant_seed_arms():
 from region_guard_fixture import call
 from teleop_v2.region_stopping_guard import RegionGuard
 from teleop_v2.motion import JointState
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002);cert=replace(cert,radii=np.full((1,20),.001));c=RegionCache(cert,expected_builder_identity=builder_identity(ctx));x=q.copy();x[0]+=.3
 r=RegionRequest(1,ctx,x-.1,x+.1,x-1e-6,x+1e-6);c.queue(r);c.next_request();z=result(c,r);radius=z.radius.copy();radius[14:16]=p.tracking_error[14:16]+1e-8;c.install(replace(z,radius=radius));g=RegionGuard(cert,p,w,expected_context=ctx,region_cache=c)
 origin=origin.copy();origin[list(cert.qpos_ids)]=x;v=np.zeros(20);v[0]=.1;s=JointState.create(x,v);n=JointState.create(x+v*.002,v)
 d=call(g,s,wheel,origin,ctx,next_reference=n,ordinary_groups=('left','head'));assert not d.accepted and d.brake_valid and d.affected_groups==('head',)


def test_ordinary_candidate_probe_cannot_repin_or_evict_current_fallback():
 c,cert,q,ctx=fixture();r=request(c,q,1);c.queue(r);c.next_request();old=c.install(result(c,r));c.contains(q,q,cert.tracking_error)
 r=request(c,q+.3,2);c.queue(r);c.next_request();future=c.install(result(c,r));assert c.contains(q+.3,q+.3,cert.tracking_error,pin=False)[0]==future
 r=request(c,q+.6,3);c.queue(r);c.next_request();c.install(result(c,r));assert c.contains(q,q,cert.tracking_error)[0]==old
