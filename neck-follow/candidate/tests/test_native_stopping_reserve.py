import numpy as np
import pytest
from region_guard_fixture import objects,call
from teleop_v2.stopping_reserve import stopping_set
from teleop_v2.native_stopping_reserve import NativeStoppingKernel

@pytest.fixture(scope='module')
def kernel(tmp_path_factory):return NativeStoppingKernel.build(tmp_path_factory.mktemp('region-native'))

def test_native_matches_original_signed_interval_oracle_and_padded_stopping_sets(kernel):
 p,w,*_=objects();rng=np.random.default_rng(1281)
 for profile in(p,w):
  n=len(profile.names)
  for i in range(400):
   q=rng.uniform(-1,1,n);v=rng.uniform(-.95,.95,n)*profile.reference_velocity;a=rng.uniform(-1,1,n)*profile.reference_acceleration;mask=rng.uniform(0,1,n)>.4;t=(0.,.002,.065)[i%3]
   try:expected=stopping_set(q,v,a,profile,reaction_s=t,ordinary_mask=mask)
   except ValueError:
    with pytest.raises(ValueError):kernel.stopping_set(q,v,a,profile,reaction_s=t,ordinary_mask=mask)
    continue
   actual=kernel.stopping_set(q,v,a,profile,reaction_s=t,ordinary_mask=mask)
   for name in('lower','upper','brake_time','brake_travel','total_travel','peak_velocity'):np.testing.assert_allclose(getattr(actual,name),getattr(expected,name),rtol=3e-14,atol=3e-14)

@pytest.mark.parametrize('kind',['nan','inf','shape','acceleration','velocity','reaction','mask'])
def test_native_fails_closed_malformed_state_and_limits(kernel,kind):
 p,*_=objects();n=len(p.names);q=np.zeros(n);v=q.copy();a=q.copy();kw={}
 if kind=='nan':q[0]=float('nan')
 if kind=='inf':v[0]=float('inf')
 if kind=='shape':q=q[:-1]
 if kind=='acceleration':a[0]=p.reference_acceleration[0]+2e-10
 if kind=='velocity':v[0]=p.motion_velocity[0]+2e-10
 if kind=='reaction':kw['reaction_s']=.065001
 if kind=='mask':kw['ordinary_mask']=np.ones(n,dtype=int)
 with pytest.raises(ValueError):kernel.stopping_set(q,v,a,p,**kw)

def test_binary_source_pin_and_guard_selection_required(kernel):
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002)
 with pytest.raises(ValueError):NativeStoppingKernel(kernel.path,'0'*64,expected_source_sha256=kernel.source_sha256)
 with pytest.raises(ValueError):type(g)(cert,p,w,expected_context=ctx,stopping_kernel=kernel)
 g=type(g)(cert,p,w,expected_context=ctx,stopping_kernel=kernel,expected_stopping_kernel_identity=kernel.identity)
 assert call(g,s,wheel,origin,ctx).accepted
 assert g.stopping_kernel_identity==kernel.identity
