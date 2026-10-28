"""Requalified synchronous native-action FIFO; original wire bytes stay intact."""
from dataclasses import replace
import json,sys
from pathlib import Path
from queue import Empty,Full
from types import SimpleNamespace
import pytest
from teleop_v2.model import PROJECT
from teleop_v2.actions import parse_action,encode_action
from teleop_v2.loopback import (received_actions_channel,NATIVE_ACTION_FRAME_POLICY,
    LoopbackTransport,XR_CONTROL_POLICY)
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.shared_frame_fifo import SharedFrameFifo
from test_body_runtime import configuration,inputs
from teleop_v2.body_runtime import BodyRuntime
sys.path.insert(0,str(PROJECT/'tools'))
import native_route


def saved_events():
    raw=json.loads((PROJECT/'qualification/fixtures/body-native-action-burst-v1.json').read_text())
    return [dict(kind='action',participant_id='operator',data=bytes.fromhex(r['raw_hex']),
        parsed_action=parse_action(bytes.fromhex(r['raw_hex'])),received_ns=r['native_received_ns'],priority_stop=False)for r in raw['rows']]


def test_every_accepted_native_action_is_immediately_visible_immutable_and_ordered():
    events=saved_events();q=received_actions_channel(64,NATIVE_ACTION_FRAME_POLICY)
    try:
        assert type(q)is SharedFrameFifo
        for i in range(64):q.put_nowait(events[i%len(events)])
        with pytest.raises(Full):q.put_nowait(events[0])
        assert q.receipt()['published']==64 and q.receipt()['slot_overwrites']==0
        for i in range(64):assert q.get_nowait()==events[i%len(events)]
        with pytest.raises(Empty):q.get_nowait()
        event=dict(events[0]);q.put_nowait(event);event['received_ns']=-1
        assert q.get_nowait()==events[0]
        assert q.receipt()['published']==q.receipt()['consumed']==65
    finally:q.close()


def test_large_original_times_and_sequences_survive_without_float_or_receipt_redating():
    original=next(e for e in saved_events()if e['parsed_action'].action.action_type=='focus')
    a=original['parsed_action'].action;big=2**60+123
    raw=encode_action(replace(a,sequence=big,source_time_ns=big,edge_source_ns=big))
    event=dict(original,data=raw,parsed_action=parse_action(raw),received_ns=big+999)
    q=received_actions_channel(64,NATIVE_ACTION_FRAME_POLICY)
    try:
        q.put_nowait(event);got=q.get_nowait()
        assert got==event and got['parsed_action'].action.source_time_ns==big
        assert got['parsed_action'].action.sequence==big and got['received_ns']==big+999
    finally:q.close()


def test_unselected_route_retains_its_original_queue():
    q=received_actions_channel(64)
    try:assert type(q)is AtomicPipeQueue
    finally:q.close()


@pytest.mark.parametrize('policy',[True,1,{},[],NATIVE_ACTION_FRAME_POLICY+'-unknown'])
def test_unknown_policy_cannot_create_an_unreviewed_channel(policy):
    with pytest.raises(ValueError,match='action_handoff_policy'):received_actions_channel(64,policy)


def test_selected_native_frames_require_the_explicit_owner_route_before_resources(tmp_path):
    output=tmp_path/'must-not-exist'
    with pytest.raises(ValueError,match='declared_30ms_owner_route'):
        LoopbackTransport(output,action_handoff_policy=NATIVE_ACTION_FRAME_POLICY)
    assert not output.exists()


def test_actual_body_route_selects_the_new_native_boundary(configuration,monkeypatch):
    options=[]
    class Renderer:
        def __init__(self,xml,model_hash,profile,*,camera_mount):self.profile=profile
        def export_frame_channel(self):return 'synthetic-frame-channel'
        def close(self):return {}
    class Transport:
        def __init__(self,*args,**kwargs):options.append(kwargs)
        def close(self):return {}
    monkeypatch.setattr(native_route,'RenderWorker',Renderer)
    monkeypatch.setattr(native_route,'LoopbackTransport',Transport)
    with BodyRuntime(configuration,workers=False)as runtime:
        route=native_route.NativeRoute(runtime,'synthetic-only',decoded_rgb=True,browser_clock_epoch='synthetic-source')
        assert route.action_handoff_policy==NATIVE_ACTION_FRAME_POLICY
        assert options[0]['action_handoff_policy']==NATIVE_ACTION_FRAME_POLICY
        assert native_route.action_handoff_for(SimpleNamespace())is None
