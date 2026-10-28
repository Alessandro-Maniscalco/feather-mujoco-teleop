import json
from quest_collect import HealthMonitor

def test_fault_is_reported_without_wearer_and_repeated_fault_is_deduplicated(tmp_path,capsys):
    monitor=HealthMonitor(tmp_path)
    good=dict(original_ns='12',label='Holding',state={'enabled':False},frames=3)
    assert monitor.observe(good,100)['status']=='observing'
    bad={**good,'transport':{'ordinaryTransport':{'failed':True,'reason':'Control stream closed (1008): refused'}}}
    row=monitor.observe(bad,200)
    assert row['status']=='fault' and row['reason'].endswith('refused')
    assert monitor.observe(bad,300)is None
    assert len(capsys.readouterr().out.splitlines())==2
    current=json.loads((tmp_path/'health.json').read_text())
    assert current['host_observed_ns']=='300' and current['original_ns']=='12'
    assert not current['automatic_enable']

def test_fault_label_and_lost_observer_are_explicit(tmp_path):
    monitor=HealthMonitor(tmp_path)
    assert monitor.observe({'label':'Fault'},1)['status']=='fault'
    row=monitor.observe({},2,unavailable='cdp_evaluation_failed')
    assert row['status']=='unavailable' and row['reason']=='cdp_evaluation_failed'

def test_owner_collision_hold_is_visible_without_transport_failure(tmp_path):
    monitor=HealthMonitor(tmp_path)
    owner={'phase':'supported_hold','reason':'collision_threshold','observed_ns':'123'}
    row=monitor.observe({'label':'Holding','owner':owner},200)
    assert row['status']=='hold' and row['reason']=='collision_threshold'
    assert row['owner']['observed_ns']=='123'
