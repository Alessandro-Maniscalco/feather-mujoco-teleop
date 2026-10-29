"""Explicit current route composition must preserve the underlying verdict."""
from pathlib import Path
import pytest
import read_g34_course as route
import rhoda_readback

@pytest.mark.parametrize('verdict,checks,expected',[(
 'Pass current scoped checks',{'original200':True},True),(
 'Fail current scoped checks',{'original200':False},False),(
 'Historical observations only',{'original200':True},False),(
 'Pass current scoped checks',{'current_source_binding':False},False)])
def test_explicit_rhoda_route_preserves_current_original_and_source_checks(monkeypatch,verdict,checks,expected):
 def read(*args, latency_profile_name="local-v1"):return dict(verdict=verdict,checks=checks,original_inputs={'/original':'original-hash'})
 monkeypatch.setattr(rhoda_readback,'read',read)
 report,intervals=route.analyze('/run','/candidate','/course','/browser',rhoda=True)
 assert report['passed']is expected and report['checks']==checks
 assert report['normal']['verdict']==verdict and report['bound_input_files']=={'/original':'original-hash'}
 assert report['admission']is False and intervals=={}

def test_rhoda_reader_failure_does_not_fall_back_to_legacy(monkeypatch):
 def fail(*args, latency_profile_name="local-v1"):raise ValueError('missing original coverage')
 monkeypatch.setattr(rhoda_readback,'read',fail)
 with pytest.raises(ValueError,match='missing original coverage'):
  route.analyze('/run','/candidate','/course','/browser',rhoda=True)
