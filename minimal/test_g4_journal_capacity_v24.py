"""Exact selection and baseline retention behavior."""
import copy,json
from pathlib import Path
import pytest
import route_endurance as route
import g4_campaign as campaign

def test_only_exact_rolling_retention_selects_512():
 path=Path(route.__file__).with_name('g4_rolling_retention.json')
 value=campaign.load_retention(path,campaign.digest(path))
 assert value==route.g4_rolling_retention() and value['journal_ring_capacity']==512
 assert 'journal_ring_capacity' not in route.g4_retention()
 assert 'journal_ring_capacity' not in route.g4_diagnostic_retention()
 assert route.g4_storage_bytes(value)==576*1024**2

@pytest.mark.parametrize('bad',[None,256,511,513,True,'512'])
def test_changed_retention_capacity_rejects(tmp_path,bad):
 value=route.g4_rolling_retention();value['journal_ring_capacity']=bad
 p=tmp_path/'profile.json';p.write_text(json.dumps(value))
 with pytest.raises(ValueError,match='exact_prospective_g4'):campaign.load_retention(p,campaign.digest(p))

def test_missing_capacity_rejects(tmp_path):
 value=route.g4_rolling_retention();del value['journal_ring_capacity']
 p=tmp_path/'profile.json';p.write_text(json.dumps(value))
 with pytest.raises(ValueError,match='exact_prospective_g4'):campaign.load_retention(p,campaign.digest(p))
