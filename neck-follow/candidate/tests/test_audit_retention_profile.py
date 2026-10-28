import copy,json
import pytest
from teleop_v2.model import PROJECT,SimulationProfile
from teleop_v2.journal_retention import POLICY

def test_streaming_profile_retains_every_motion_and_freshness_setting():
 old=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-prospective.json');new=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-streaming-prospective.json')
 assert new.raw['operator_audit_retention_policy']==POLICY
 changed={key for key in set(old.raw)|set(new.raw)if old.raw.get(key)!=new.raw.get(key)}
 assert changed=={'identity','operator_audit_retention_policy','audit_storage_approval_sha256'}

@pytest.mark.parametrize('bad',[None,False,'unbounded-memory','discard-originals'])
def test_unknown_or_implicit_retention_cannot_select_the_streaming_profile(tmp_path,bad):
 raw=copy.deepcopy(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-streaming-prospective.json').raw);raw['operator_audit_retention_policy']=bad
 p=tmp_path/'p.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='explicit_original_journal_retention_required'):SimulationProfile.load(p)


def test_xr_buffer_profile_changes_only_declared_diagnostic_and_control_implementation_bounds():
 old=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-cached-smt-prospective.json')
 new=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-prospective.json')
 changed={k for k in set(old.raw)|set(new.raw)if old.raw.get(k)!=new.raw.get(k)}
 assert changed=={'identity','operator_journal_ring_capacity','operator_control_lane_policy'}
 assert new.raw['operator_journal_ring_capacity']==256


@pytest.mark.parametrize('key,value',[('operator_journal_ring_capacity',True),('operator_journal_ring_capacity',64),('operator_journal_ring_capacity',4096),('operator_control_lane_policy',None),('operator_control_lane_policy','unknown')])
def test_unqualified_xr_bounds_reject(key,value,tmp_path):
 raw=copy.deepcopy(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-prospective.json').raw)
 raw[key]=value;p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)
