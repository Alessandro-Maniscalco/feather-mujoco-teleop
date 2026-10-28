import copy
import numpy as np,pinocchio as pin,pytest
from teleop_v2.model import SimulationProfile,PROJECT
from teleop_v2.rate_policy import policy_for_profile
from teleop_v2.source_history import SourceHistory
from teleop_v2.history_codec import encode_history,estimate_packed
from teleop_v2.rendering import stereo_for_profile
from teleop_v2.decoded_rgb import MAX_PIXELS
from test_source_history import sample

@pytest.mark.parametrize('relative',[False,True])
def test_normal_derivatives_keep_original_time_and_use_explicit_caps(relative):
 h=SourceHistory()
 for i in range(1,9):
  t=1_000_000_000+i*10_000_000;s=sample(i,t,position=(.25*t/1e9,0.,0.),rotation=pin.exp3(np.array([0.,0.,.8*t/1e9])))
  h.observe(s,t+1)
 kwargs=dict(clock_rate_bound_ppm=200)if relative else{}
 packed=encode_history(h.snapshot(),**kwargs)
 actual=estimate_packed(packed,s,t+1,linear_cap_m_s=.35,angular_cap_rad_s=1.2,**kwargs)
 np.testing.assert_allclose(actual.linear,[.25,0,0],atol=1e-12,rtol=0)
 np.testing.assert_allclose(actual.angular,[0,0,.8],atol=1e-12,rtol=0)
 assert actual.admitted and not actual.saturated and actual.expiry_ns==t+200_000_000
 old=estimate_packed(packed,s,t+1,**kwargs)
 assert old.saturated and np.linalg.norm(old.linear)==pytest.approx(.020)and np.linalg.norm(old.angular)==pytest.approx(.1)

@pytest.mark.parametrize('bad',[True,0.,float('nan'),3.])
def test_custom_caps_fail_closed(bad):
 p=SimulationProfile.load(PROJECT/'profiles/normal-teleop-body-prospective.json');raw=copy.deepcopy(p.raw);raw['operator_task_rates']['linear_m_s']=bad
 with pytest.raises(ValueError):policy_for_profile(SimulationProfile(raw))

def test_nominal_rays_fit_native_budget():
 p=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-held-ff-prospective.json');stereo=stereo_for_profile(p)
 assert stereo.width*2*stereo.height<=MAX_PIXELS and stereo.baseline_m==.12
 for side in ('left','right'):
  eye=stereo.eye(side)
  assert eye.width==320 and eye.height==200
  assert eye.fx==pytest.approx(737/6)and eye.fy==pytest.approx(737/6)
  assert eye.cx==160 and eye.cy==100
  assert eye.width/eye.fx==pytest.approx(1920/737)
  assert eye.height/eye.fy==pytest.approx(1200/737)
