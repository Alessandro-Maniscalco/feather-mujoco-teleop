"""Read-only/mocked capacity boundary and reporting; no owners or recordings."""
import json
from types import SimpleNamespace
import pytest
import g4_campaign as g4
import route_endurance as route

@pytest.mark.parametrize('kind, profile', [('full',route.g4_retention()),('rolling',route.g4_rolling_retention()),('diagnostic',route.g4_diagnostic_retention())])
def test_retention_report_and_unchanged_preflight_threshold(tmp_path,monkeypatch,kind,profile):
    cap=route.g4_storage_bytes(profile);required=profile['reserve_bytes']+profile['safety_bytes']+cap
    monkeypatch.setattr(g4.shutil,'disk_usage',lambda _:SimpleNamespace(free=required))
    assert g4.storage_preflight(tmp_path,profile)['required_free_bytes']==required
    monkeypatch.setattr(g4.shutil,'disk_usage',lambda _:SimpleNamespace(free=required-1))
    with pytest.raises(ValueError,match='g4_retention_plus_8_gib'):g4.storage_preflight(tmp_path,profile)
    monkeypatch.setattr(g4.shutil,'disk_usage',lambda _:SimpleNamespace(free=required))
    called=[];monkeypatch.setattr(g4,'verify_cold_campaign',lambda x:called.append(x))
    marker=tmp_path/'retention';marker.write_text(json.dumps(profile))
    assert g4.load_retention(marker,g4.digest(marker))==profile
    assert profile['complete_originals_required'] is (kind!='rolling')
    cold={'schema':'fixture','count':30,'complete':True,'retained_storage':{'device_id':tmp_path.stat().st_dev,'logical_bytes':3,'allocated_bytes':4096,'file_count':1}}
    report=g4.verify_campaign_retention(marker,g4.digest(marker),cold,storage_path=tmp_path)
    assert called==[cold] and report['owner_browser_journal_storage']['required_free_bytes']==required
    note=report['browser_retention_note']
    if kind=='rolling':assert '64MiB' in note and 'evicted' in note and '1.25GiB' not in note
    elif kind=='diagnostic':assert '64MiB' in note and 'complete' in note and 'evicted' not in note and '1.25GiB' not in note
    else:assert note=='Raw browser rows are streamed and capped at12GiB; only the gzip original is retained under the1.25GiB gzip6 file cap, so the raw bound is not double-counted as staged disk.'
