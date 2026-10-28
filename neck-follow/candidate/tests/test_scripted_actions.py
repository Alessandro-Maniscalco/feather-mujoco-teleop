"""Synthetic client production-codec/dispatcher roundtrips; no native claim."""
from dataclasses import replace
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from scripted_actions import ActionBootstrap, ScriptedActions
from teleop_v2.actions import (
    ActionDispatcher, SelectionEvidence, WireAck, WirePresentation,
    decode_action, encode_ack,
)
from teleop_v2.domain import FrameReference, GenerationStamp, MS
from teleop_v2.transport import ClockProof
from test_domain import Rig, POSE


class ClientRig:
    def __init__(self):
        self.rig = Rig()
        self.rig.s.revise(self.rig.now, source_clock_epoch="local-monotonic")
        self.rig.refresh()
        self.rig.rest()
        s = self.rig.s
        initial = replace(s.stamp("left"), grab_generation=0)
        self.bootstrap = ActionBootstrap("sim", "operator", "simulator", "local-monotonic", initial,
                                        tuple(s.channels[c].generation for c in ("left", "right")))
        self.outgoing = []
        self.client = ScriptedActions(self.bootstrap, lambda raw:self.outgoing.append(raw) or True, autostart=False)
        self.proof = ClockProof("local-monotonic", 0, 0, self.rig.now, self.rig.now+10_000*MS, 0)
        def select(channel, witness, shown, observation, now_ns):
            assert witness.coordinate_frame == "world"
            return SelectionEvidence(POSE, observation.sequence, shown.reference)
        self.dispatcher = ActionDispatcher(s, select=select)
        self.receipts = []

    def step(self, *, deliver=True, ack=True, frame=True):
        self.rig.refresh(self.rig.now+17*MS,frame=frame)
        self.rig.rest()
        self.dispatcher.tick(self.rig.now)
        self.client.sample(self.rig.now)
        packets, self.outgoing = self.outgoing, []
        if deliver:
            for raw in packets:
                response = self.dispatcher.dispatch(raw, self.rig.now, authenticated_participant="operator", proof=self.proof)
                if response:
                    self.receipts.append(response)
                    if ack:
                        assert self.client.offer_ack({"kind":"ack", "participant_id":"simulator", "data":encode_ack(response)})
        return packets

    def prepare(self):
        for side in ("left", "right"):
            assert self.client.set_state("tracking", side, True, source_ns=self.rig.now)
        assert self.client.set_state("focus", "global", True, source_ns=self.rig.now)
        assert self.client.set_state("neutral", "global", True, source_ns=self.rig.now)
        self.step()
        self.step()
        identity = self.client.request_calibrate(source_ns=self.rig.now)
        self.step()
        self.step()
        assert any(a.action_id == identity and a.accepted for a in self.receipts)
        assert self.client.set_state("grip", "left", True, source_ns=self.rig.now)
        self.step()
        self.step()

    def grab(self, *, ack=True):
        shown = WirePresentation(self.rig.ref,self.rig.now,self.rig.now+1000*MS)
        identity = self.client.request_grab("left",shown,(0.,0.,0.),(1.,0.,0.),source_ns=self.rig.now)
        self.step(ack=ack,frame=False)
        return identity


def test_roundtrip_acquires_only_acknowledged_server_anchor_and_world_reference():
    r = ClientRig()
    r.prepare()
    assert not r.client.snapshot.acquisitions
    identity = r.grab()
    assert not r.client.snapshot.acquisitions
    r.step()
    grant = r.client.snapshot.authority("left",r.rig.now)
    assert grant and grant.action_id == identity and grant.anchor == POSE
    accepted = next(a for a in r.receipts if a.action_id == identity)
    assert grant.stamp == accepted.stamp and grant.reference == accepted.reference
    assert grant.observation_sequence == accepted.observation_sequence
    assert r.client.snapshot.authority("left",r.rig.now+201*MS) is None


def test_source_sampling_preserves_edge_time_until_actual_change_and_wire_release():
    r = ClientRig()
    original = r.rig.now
    assert r.client.set_state("grip","left",True,source_ns=original)
    first = [decode_action(x) for x in r.step(deliver=False)]
    second = [decode_action(x) for x in r.step(deliver=False)]
    a = next(x for x in first if x.action_type == "grip" and x.channel == "left")
    b = next(x for x in second if x.action_type == "grip" and x.channel == "left")
    assert a.edge_source_ns == b.edge_source_ns == original
    assert a.edge_generation == b.edge_generation == 1
    assert b.source_time_ns > a.source_time_ns and b.sequence > a.sequence
    assert r.client.set_state("grip","left",False,source_ns=r.rig.now)
    release = next(decode_action(x) for x in r.step(deliver=False) if decode_action(x).action_type == "release" and decode_action(x).channel == "left")
    assert release.edge_generation == 2 and not release.pressed


@pytest.mark.parametrize("mutation", ("sender","recipient","robot","session","config","model","action_id","sequence","future_ack","frame"))
def test_wrong_or_retired_ack_cannot_mint_acquisition(mutation):
    r = ClientRig()
    r.prepare()
    identity = r.grab(ack=False)
    ack = next(a for a in r.receipts if a.action_id == identity)
    assert ack.accepted
    sender = "simulator"
    if mutation == "sender": sender = "operator"
    elif mutation == "recipient": ack = replace(ack,participant_id="other")
    elif mutation == "robot": ack = replace(ack,robot_id="other")
    elif mutation in ("session","config","model"):
        key = {"session":"session_epoch","config":"config_hash","model":"model_hash"}[mutation]
        ack = replace(ack,stamp=replace(ack.stamp,**{key:"retired"}))
    elif mutation == "action_id": ack = replace(ack,action_id="unknown")
    elif mutation == "sequence": ack = replace(ack,sequence=ack.sequence+1)
    elif mutation == "future_ack": ack = replace(ack,ack_time_ns=r.rig.now+100*MS)
    else: ack = replace(ack,reference=replace(ack.reference,frame_id=999))
    assert r.client.offer_ack({"kind":"ack","participant_id":sender,"data":encode_ack(ack)})
    r.step(deliver=False)
    assert not r.client.snapshot.acquisitions and r.client.snapshot.rejected_acks


@pytest.mark.parametrize("revoke", ("release","tracking","focus","b","stop"))
def test_pending_grab_ack_after_local_revocation_cannot_reacquire(revoke):
    r = ClientRig()
    r.prepare()
    identity = r.grab(ack=False)
    ack = next(a for a in r.receipts if a.action_id == identity)
    assert ack.accepted
    if revoke == "stop": r.client.request_stop(source_ns=r.rig.now)
    elif revoke == "release": r.client.set_state("grip","left",False,source_ns=r.rig.now)
    elif revoke == "tracking": r.client.set_state("tracking","left",False,source_ns=r.rig.now)
    else: r.client.set_state(revoke,"global",revoke == "b",source_ns=r.rig.now)
    r.step(deliver=False)
    r.client.offer_ack({"kind":"ack","participant_id":"simulator","data":encode_ack(ack)})
    r.step(deliver=False)
    assert not r.client.snapshot.acquisitions


def test_stop_has_pending_capacity_when_ordinary_request_queue_full():
    r = ClientRig()
    for _ in range(32): assert r.client.request_calibrate(source_ns=r.rig.now)
    assert r.client.request_calibrate(source_ns=r.rig.now) is None
    identity = r.client.request_stop(source_ns=r.rig.now)
    assert identity is not None
    packets = [decode_action(x) for x in r.step(deliver=False)]
    assert any(a.action_id == identity and a.action_type == "stop" for a in packets)


def test_b_press_survives_full_ordinary_queue_and_preserves_original_edge_source():
    r=ClientRig()
    for _ in range(32):assert r.client.request_calibrate(source_ns=r.rig.now)
    original=r.rig.now
    assert r.client.set_state("b","global",True,source_ns=original)
    packets=[decode_action(raw) for raw in r.step(deliver=False)]
    press=next(a for a in packets if a.action_type=="b")
    assert press.pressed and press.source_time_ns==press.edge_source_ns==original


def test_short_b_tap_retains_press_and_releases_only_after_authenticated_delivery():
    r=ClientRig()
    original=r.rig.now
    assert r.client.set_state("b","global",True,source_ns=original)
    assert r.client.set_state("b","global",False,source_ns=original+1)
    first=[decode_action(raw) for raw in r.step()]
    press=next(a for a in first if a.action_type=="b")
    assert press.pressed and press.edge_generation==1 and press.edge_source_ns==original
    assert r.rig.s.stop_latched
    second=[decode_action(raw) for raw in r.step()]
    release=next(a for a in second if a.action_type=="b")
    assert not release.pressed and release.edge_generation==2 and release.edge_source_ns==original+1


def test_presentation_mailbox_preserves_original_frame_and_times_and_waits_for_ack():
    r=ClientRig()
    shown=WirePresentation(r.rig.ref,r.rig.now,r.rig.now+1000*MS)
    assert r.client.set_presentation(shown)
    assert not r.client.snapshot.presentation_ready(r.rig.now)
    first=[decode_action(raw) for raw in r.step(frame=False)]
    sent=next(a for a in first if a.action_type=="presentation")
    assert sent.presented_frame==shown
    second=[decode_action(raw) for raw in r.step(frame=False)]
    repeated=next(a for a in second if a.action_type=="presentation")
    assert repeated.presented_frame==shown and repeated.source_time_ns>sent.source_time_ns
    assert r.client.snapshot.presentation_ready(r.rig.now)
    assert r.client.snapshot.presentation_receipt.presentation.reference==shown.reference
    assert not r.client.set_presentation(replace(shown,presented_ns=shown.presented_ns-1))


def test_expired_pending_ack_and_duplicate_ack_cannot_renew_authority():
    r = ClientRig()
    r.prepare()
    identity = r.grab(ack=False)
    ack = next(a for a in r.receipts if a.action_id == identity)
    assert ack.accepted
    r.rig.now += 200*MS
    r.client.offer_ack({"kind":"ack","participant_id":"simulator","data":encode_ack(ack)})
    r.step(deliver=False)
    assert not r.client.snapshot.acquisitions and r.client.snapshot.pending_expired


def test_duplicate_acquisition_ack_is_rejected_without_changing_grant():
    r=ClientRig()
    r.prepare()
    identity=r.grab()
    ack=next(a for a in r.receipts if a.action_id==identity)
    r.step()
    before=r.client.snapshot.authority("left",r.rig.now)
    assert before is not None
    rejected=r.client.snapshot.rejected_acks
    r.client.offer_ack({"kind":"ack","participant_id":"simulator","data":encode_ack(ack)})
    r.step()
    assert r.client.snapshot.authority("left",r.rig.now)==before
    assert r.client.snapshot.rejected_acks>rejected


def test_queued_discrete_command_preserves_original_time_and_stamp():
    r=ClientRig()
    original,stamp=r.rig.now,r.client.snapshot.stamp
    identity=r.client.request_calibrate(source_ns=original)
    r.rig.now += 100*MS
    packets=[decode_action(raw) for raw in r.step(deliver=False)]
    action=next(a for a in packets if a.action_id==identity)
    assert action.source_time_ns==original and action.stamp==stamp
    expired=r.client.request_stop(source_ns=original)
    r.rig.now += 100*MS
    packets=[decode_action(raw) for raw in r.step(deliver=False)]
    assert all(a.action_id!=expired for a in packets)


def test_queued_grab_click_cannot_move_to_later_release_repress_edge():
    r=ClientRig()
    r.prepare()
    shown=WirePresentation(r.rig.ref,r.rig.now,r.rig.now+1000*MS)
    identity=r.client.request_grab("left",shown,(0.,0.,0.),(1.,0.,0.),source_ns=r.rig.now)
    r.client.set_state("grip","left",False,source_ns=r.rig.now)
    r.client.set_state("grip","left",True,source_ns=r.rig.now+1)
    packets=[decode_action(raw) for raw in r.step(deliver=False)]
    assert identity is not None and all(a.action_id!=identity for a in packets)
    assert not r.client.snapshot.acquisitions


def test_reset_readiness_requires_explicit_fresh_neutral_inputs():
    r=ClientRig()
    assert not r.client.snapshot.reset_inputs_ready(r.rig.now)
    for side in ("left","right"):
        r.client.set_state("tracking",side,True,source_ns=r.rig.now)
    for kind in ("focus","neutral"):
        r.client.set_state(kind,"global",True,source_ns=r.rig.now)
    r.step()
    r.step()
    assert r.client.snapshot.reset_inputs_ready(r.rig.now)
    assert not r.client.snapshot.reset_inputs_ready(r.rig.now+200*MS)
