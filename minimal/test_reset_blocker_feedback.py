"""Read-only reset blocker reporting, using the actual action dispatcher."""
import copy
import os
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from test_actions import ActionRig
from teleop_v2.operator_link import feedback,pack
import browser_actions

@pytest.fixture
def rig():
    r=ActionRig(require_enable=True);r.stop_ready();return r

def test_empty_snapshot_is_descriptive_and_read_only(rig):
    d=rig.dispatcher;s=rig.s
    before=(s.stop_latched,s.stop_generation,s.operator_enabled,s.calibrated,s._gesture_start,d._b_hold_source,d._reset_eligible_since_ns,copy.deepcopy(d._leases))
    assert d.reset_blockers(rig.now)==[]
    assert before==(s.stop_latched,s.stop_generation,s.operator_enabled,s.calibrated,s._gesture_start,d._b_hold_source,d._reset_eligible_since_ns,d._leases)

@pytest.mark.parametrize('change,expected',[('focus','focus'),('neutral','neutral'),('tracking_left','tracking_left'),('tracking_right','tracking_right'),('grip_left','grip_left'),('grip_right','grip_right'),('video','video'),('health','health'),('clock','clock'),('rest','rest'),('aux_rest','rest'),('feedback_left','feedback_left'),('feedback_right','feedback_right'),('b_release','b_release'),('expired','focus')])
def test_owner_reports_current_gate_and_lease_failures(rig,change,expected):
    s=rig.s;d=rig.dispatcher
    if change=='focus':s.focused=False
    elif change=='neutral':s.sticks_neutral=False
    elif change.startswith('tracking_'):s.channels[change.split('_')[1]].tracked=False
    elif change.startswith('grip_'):s.channels[change.split('_')[1]].grip_pressed=True
    elif change=='video':s.presentation=None
    elif change=='health':s.healthy=False
    elif change=='clock':s.clock_valid=False
    elif change=='rest':s.channels['left'].stationary=False
    elif change=='aux_rest':s.auxiliary_rest_check=lambda _:False
    elif change.startswith('feedback_'):s.channels[change.split('_')[1]].observation=None
    elif change=='b_release':d._b_blocked=True
    else:rig.now+=201_000_000
    assert expected in d.reset_blockers(rig.now)
    assert s.stop_latched

def test_all_simultaneous_failures_are_reported(rig):
    rig.s.focused=False;rig.s.channels['left'].tracked=False;rig.s.presentation=None
    assert {'focus','tracking_left','video'} <= set(rig.dispatcher.reset_blockers(rig.now))

def test_active_valid_b_hold_is_not_reported_as_release_blocker(rig):
    rig.refresh();rig.rest();assert rig.state('b',True).accepted
    assert rig.s._gesture_start is not None and rig.dispatcher._b_hold_source is not None
    assert 'b_release' not in rig.dispatcher.reset_blockers(rig.now)

def test_unknown_on_diagnostic_failure_never_changes_stop(rig,monkeypatch):
    def fail(*a):raise RuntimeError('bad read')
    monkeypatch.setattr(rig.s,'_video_reason',fail)
    assert rig.dispatcher.reset_blockers(rig.now)==['unknown']
    assert rig.s.stop_latched

def test_feedback_producer_and_strict_parser_bind_actual_owner_report(rig,monkeypatch):
    r=rig;packets=[]
    r.s.focused=False
    owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions)
    owner.closed=False;owner._body_owner=True;owner._reset_blockers=True;owner.dispatcher=r.dispatcher
    owner.runtime=NS(supervisor=r.s,last_observation=NS(sample_ns=r.now),status_label='Stopped',observation_sequence=3,plant=NS(support_enabled=True),operations=NS(phase='enabled',generation=1,reason='stop'))
    owner.route=NS(transport=NS(offer_operator_feedback=lambda raw:packets.append(raw) or True))
    owner.rows=[];owner.counts={'feedback_trace_failures':0}
    monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:r.now)
    owner.feedback();parsed=feedback(packets[0])
    assert parsed['schema']=='operator-feedback-v3' and 'focus' in parsed['reset_blockers']
    assert parsed['lifecycle']['observed_ns']==r.now
    if os.environ.get('TELEOP_RESET_PACKET_OUTPUT'):
        with Path(os.environ['TELEOP_RESET_PACKET_OUTPUT']).open('xb') as output:output.write(packets[0])
    for invalid in [['focus','focus'],['video','focus'],['bogus'],[True]]:
        v=copy.deepcopy(parsed);v['reset_blockers']=invalid
        with pytest.raises(ValueError):feedback(pack(v))


def test_owner_not_stopped_reports_unknown():
    r=ActionRig(require_enable=True)
    assert not r.s.stop_latched
    assert r.dispatcher.reset_blockers(r.now)==['unknown']


def test_explicit_browser_assets_require_new_module(tmp_path):
    import shutil
    from operator_view import browser_assets,client_identity
    source=Path(__file__).resolve().parents[1]/'neck-follow/candidate/operator/camera'
    candidate=tmp_path/'candidate';camera=candidate/'operator/camera'
    shutil.copytree(source,camera)
    vendor=tmp_path/'vendor';vendor.mkdir()
    for name in ('three.module.js','three.core.js'):(vendor/name).write_text('export {}\n')
    assets=browser_assets(candidate,vendor_root=vendor)
    assert '/control-wire.mjs' in assets and len(assets)<=20
    assert client_identity(assets)[0]
    (camera/'app.mjs').unlink()
    with pytest.raises(FileNotFoundError):browser_assets(candidate,vendor_root=vendor)


def test_v3_maximum_report_fits_browser_wire_limit():
    from teleop_v2.operator_link import RESET_BLOCKERS
    from test_owner_lifecycle_feedback import value
    v=value();v['schema']='operator-feedback-v3';v['reset_blockers']=sorted(RESET_BLOCKERS)
    raw=pack(v)
    assert len(raw)<=1200
    assert feedback(raw)==v
