"""Production wire/authority boundary tests; trusted geometry is a fixture."""
from dataclasses import replace
import json

import pytest

from teleop_v2.actions import (ActionDispatcher,SelectionEvidence,SelectionWitness,
    WireAction,WirePresentation,WireAck,decode_action,encode_action,decode_ack,encode_ack)
from teleop_v2.domain import GenerationStamp,MS,MotionMode,PresentedFrame
from teleop_v2.transport import ClockProof
from test_domain import Rig,POSE


class ActionRig(Rig):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.calls=[]
        def select(channel,witness,frame,observed,now):
            self.calls.append((channel,witness,frame,observed,now))
            return SelectionEvidence(POSE,observed.sequence,frame.reference)
        self.dispatcher=ActionDispatcher(self.s,select=select)
        self.proof=ClockProof("xr",0,0,self.now,self.now+10_000*MS,0)
        self.sequences={};self.states={}
        self.heartbeat_inputs()

    def heartbeat_inputs(self):
        for kind,channel,value in (("tracking","left",True),("tracking","right",True),
            ("focus","global",True),("neutral","global",True),("release","left",False),("release","right",False)):
            assert self.state(kind,value,channel).accepted

    def action(self,kind,channel="global",**changes):
        stream=("grip" if kind=="release" else kind,channel)
        sequence=self.sequences.get(stream,0)+1;self.sequences[stream]=sequence
        stamp=self.s.stamp(channel) if channel in self.s.channels else replace(self.s.stamp("left"),grab_generation=0)
        return WireAction(kind,f"{kind}-{channel}-{sequence}","sim","operator",channel,stamp,sequence,self.now,"xr",**changes)

    def send(self,action,**kwargs):
        return self.dispatcher.dispatch(encode_action(action),self.now,authenticated_participant=kwargs.get("authenticated_participant","operator"),proof=kwargs.get("proof",self.proof))

    def state(self,kind,pressed,channel="global",*,edge_source=None):
        stream=("grip" if kind=="release" else kind,channel)
        prior=self.states.get(stream)
        edge=0 if prior is None else prior[1]+(pressed!=prior[0])
        edge_ns=(self.now if edge_source is None else edge_source) if prior is None or pressed!=prior[0] else prior[2]
        self.states[stream]=(pressed,edge,edge_ns)
        return self.send(self.action(kind,channel,pressed=pressed,edge_generation=edge,edge_source_ns=edge_ns))

    def wire_grab(self,*,shown=None):
        self.refresh()
        assert self.state("grip",True,"left").accepted
        grip=self.states[("grip","left")]
        shown=shown or WirePresentation(self.ref,self.frame.presented_ns,self.frame.valid_until_ns)
        return self.action("begin_grab","left",presented_frame=shown,selection=SelectionWitness(grip[1],grip[2],(0.,0.,0.),(1.,0.,0.)))

    def stop_ready(self):
        assert self.state("b",True).accepted
        self.refresh();self.rest()
        self.heartbeat_inputs()
        assert self.state("b",False).accepted

    def hold(self,duration=2_000*MS,*,release_edge=None):
        self.refresh()
        start=self.now
        assert self.state("b",True).accepted
        for elapsed in range(100*MS,duration,100*MS):
            self.refresh(start+elapsed);self.rest()
            self.heartbeat_inputs()
            assert self.state("b",True).accepted
        self.refresh(start+duration);self.rest()
        self.heartbeat_inputs()
        return self.state("b",False,edge_source=release_edge),start


def test_release_source_edge_cannot_be_lengthened_by_later_state_sample():
    r=ActionRig();r.stop_ready()
    # Receipt-time duration exceeds 2s, but original physical release was 1.9s.
    start=r.now+MS
    ack,_=r.hold(2_050*MS,release_edge=start+1_900*MS)
    assert ack.reason!="reset_acknowledged"
    assert r.s.stop_latched


def test_prior_exact_presented_frame_remains_valid_after_newer_presentation():
    r=ActionRig()
    action=r.wire_grab()
    r.refresh()
    assert r.ref!=action.presented_frame.reference
    ack=r.send(action)
    assert ack.accepted and ack.reference==action.presented_frame.reference


def test_reset_press_source_before_observed_rest_cannot_start_fresh_hold():
    r=ActionRig();r.stop_ready()
    edge=r.now+MS
    r.s.invalidate_stationary("left",r.seq["left"],r.now,reason="moving")
    r.refresh(r.now+10*MS);r.rest()
    r.refresh()
    ack=r.state("b",True,edge_source=edge)
    assert not ack.accepted
    assert r.s._gesture_start is None


@pytest.mark.parametrize("kind",("release","grip","b","stop","tracking","focus","neutral","calibrate","begin_grab"))
def test_action_codec_exact_roundtrip_all_declared_kinds(kind):
    r=ActionRig()
    if kind=="begin_grab":action=r.wire_grab()
    elif kind in ("stop","calibrate"):action=r.action(kind)
    else:
        channel="left" if kind in ("release","grip","tracking") else "global"
        action=r.action(kind,channel,pressed=kind!="release",edge_generation=0,edge_source_ns=r.now)
    raw=encode_action(action)
    assert len(raw)<=1200 and decode_action(raw)==action


@pytest.mark.parametrize("field,value",(("action_type",[]),("action_type",{}),("version",True),
    ("sequence",True),("source_time_ns",-1),("robot_id",None),("model_hash",""),("channel",[])))
def test_malformed_action_fields_fail_as_value_error(field,value):
    r=ActionRig();obj=json.loads(encode_action(r.action("stop")));obj[field]=value
    raw=json.dumps(obj).encode()
    with pytest.raises(ValueError):decode_action(raw)
    assert r.dispatcher.dispatch(raw,r.now,authenticated_participant="operator",proof=r.proof) is None


@pytest.mark.parametrize("field",("robot_id","model_hash","session_epoch","clock_epoch"))
def test_mandatory_action_identity_cannot_be_omitted(field):
    r=ActionRig();obj=json.loads(encode_action(r.action("stop")));del obj[field]
    with pytest.raises(ValueError):decode_action(json.dumps(obj).encode())


def test_duplicate_json_key_and_oversize_packets_are_rejected():
    r=ActionRig();raw=encode_action(r.action("stop"))
    with pytest.raises(ValueError):decode_action(raw[:-1]+b',"version":1}')
    with pytest.raises(ValueError):decode_action(b' '*1201)


@pytest.mark.parametrize("fault",("sender","robot","session","participant"))
def test_unauthenticated_or_retired_action_has_no_authority(fault):
    r=ActionRig();action=r.action("stop");sender="operator"
    if fault=="sender":sender="intruder"
    elif fault=="session":action=replace(action,stamp=replace(action.stamp,session_epoch="retired"))
    else:action=replace(action,**{"robot_id" if fault=="robot" else "participant_id":"other"})
    assert r.send(action,authenticated_participant=sender) is None
    assert not r.s.stop_latched


@pytest.mark.parametrize("age,accepted",((199*MS,True),(200*MS,False),(201*MS,False)))
def test_control_actions_use_original_source_expiry(age,accepted):
    r=ActionRig();action=r.action("stop")
    r.refresh(r.now+age)
    ack=r.send(action)
    assert ack.accepted is accepted
    assert r.s.stop_latched is accepted


def test_duplicate_action_is_idempotent_and_later_release_supersedes_old_ack():
    r=ActionRig();r.refresh()
    action=r.action("grip","left",pressed=True,edge_generation=1,edge_source_ns=r.now)
    first=r.send(action);assert first.accepted
    assert r.send(action)==first
    r.refresh()
    release=r.action("release","left",pressed=False,edge_generation=2,edge_source_ns=r.now)
    assert r.send(release).accepted
    assert r.send(action).reason=="ack_superseded"
    assert not r.s.channels["left"].grip_pressed


def test_failed_generation_press_cannot_reactivate_without_fresh_release():
    r=ActionRig();r.refresh()
    action=r.action("grip","left",pressed=True,edge_generation=1,edge_source_ns=r.now)
    assert not r.send(replace(action,stamp=replace(action.stamp,calibration_revision=0))).accepted
    r.refresh()
    retry=replace(action,sequence=action.sequence+1,source_time_ns=r.now)
    assert r.send(retry).reason=="fresh_grip_release_required"
    assert not r.s.channels["left"].grip_pressed


def test_old_stop_stamp_still_removes_permission_but_duplicate_never_reexecutes():
    r=ActionRig();action=r.action("stop")
    assert r.send(replace(action,stamp=replace(action.stamp,model_hash="old-model"))).accepted
    generation=r.s.stop_generation
    r.refresh()
    assert r.s.stop_latched and r.s.stop_generation==generation


@pytest.mark.parametrize("stream",("tracking:left","focus:global","grip:left"))
def test_begin_requires_each_fresh_admitted_state_stream(stream):
    r=ActionRig();action=r.wire_grab()
    del r.dispatcher._leases[stream]
    ack=r.send(action)
    assert not ack.accepted and not r.s.channels["left"].grabbed
    assert not r.calls


def test_grip_state_expiry_invalidates_existing_acquisition_at_exact_boundary():
    r=ActionRig();action=r.wire_grab();assert r.send(action).accepted
    source=r.dispatcher._leases["grip:left"].source.original
    r.refresh(source+200*MS)
    r.dispatcher.tick(r.now)
    assert not r.s.channels["left"].grabbed and r.s.channels["left"].release_required


@pytest.mark.parametrize("duration,reset",((1999*MS,False),(2000*MS,True),(2100*MS,True)))
def test_only_complete_original_and_receipt_hold_can_reset(duration,reset):
    r=ActionRig();r.stop_ready();ack,_=r.hold(duration)
    assert (ack.reason=="reset_acknowledged") is reset
    assert r.s.stop_latched is not reset
    assert all(not c.grabbed and c.latest is None for c in r.s.channels.values())
    assert decode_ack(encode_ack(ack))==ack


def test_explicit_stop_accepts_fresh_released_sample_before_new_hold():
    r=ActionRig();assert r.send(r.action("stop")).accepted
    r.refresh();r.rest();r.heartbeat_inputs()
    assert r.state("b",False).accepted
    ack,_=r.hold()
    assert ack.reason=="reset_acknowledged"


def test_original_stop_press_and_repeated_states_cannot_be_reset_hold():
    r=ActionRig();assert r.state("b",True).accepted
    start=r.now
    for elapsed in range(100*MS,2201*MS,100*MS):
        r.refresh(start+elapsed);r.rest();r.heartbeat_inputs()
        assert r.state("b",True).reason=="fresh_b_release_required"
    r.refresh();assert r.state("b",False).reason=="b_released"
    assert r.s.stop_latched


def test_historical_edge_clock_failure_is_controlled_rejection():
    r=ActionRig();r.stop_ready();r.refresh()
    release=r.action("b",pressed=False,edge_generation=2,edge_source_ns=0)
    # Start a fresh stream to isolate an unmappable historical edge, as in the
    # preserved independent boundary reproduction.
    r.dispatcher._cursors.pop("b:global",None)
    assert r.send(release).accepted
    r.refresh()
    press=r.action("b",pressed=True,edge_generation=3,edge_source_ns=1)
    proof=ClockProof("xr",-100,-100,r.now,r.now+1000*MS,0)
    assert r.send(press,proof=proof).reason=="b_edge_clock"


def test_missing_b_heartbeat_breaks_continuity_despite_later_held_state():
    r=ActionRig();r.stop_ready();r.refresh();assert r.state("b",True).accepted
    r.refresh(r.now+100*MS);r.rest();r.heartbeat_inputs()
    r.refresh(r.now+100*MS);r.rest();r.heartbeat_inputs()
    assert r.state("b",True).reason=="fresh_b_release_required"
    assert r.s._gesture_start is None


@pytest.mark.parametrize("fault",("unknown_capture","owner_exception","wrong_observation","wrong_reference","client_anchor","coordinate_frame"))
def test_selection_never_uses_unqualified_or_client_anchor(fault):
    r=ActionRig();action=r.wire_grab()
    if fault=="unknown_capture":action=replace(action,presented_frame=replace(action.presented_frame,reference=replace(action.presented_frame.reference,frame_id=999)))
    elif fault=="owner_exception":
        def broken(*_):raise RuntimeError("geometry unavailable")
        r.dispatcher.select=broken
    elif fault in ("wrong_observation","wrong_reference"):
        r.dispatcher.select=lambda c,w,f,o,n:SelectionEvidence(POSE,o.sequence+int(fault=="wrong_observation"),replace(f.reference,frame_id=999) if fault=="wrong_reference" else f.reference)
    else:
        obj=json.loads(encode_action(action))
        if fault=="client_anchor":obj["payload"]["anchor"]={"position":[0,0,0],"orientation":[0,0,0,1]}
        else:obj["payload"]["selection"]["coordinate_frame"]="controller"
        with pytest.raises(ValueError):decode_action(json.dumps(obj).encode())
        return
    assert not r.send(action).accepted
    assert not r.s.channels["left"].grabbed


@pytest.mark.parametrize("fault",("grabs","action_type","reset_reason","anchor"))
def test_ack_cannot_omit_or_contradict_authority_evidence(fault):
    r=ActionRig();ack=r.send(r.action("stop"));obj=json.loads(encode_ack(ack))
    if fault=="grabs":obj["grab_generation"]=1
    elif fault=="action_type":obj["action_type"]=[]
    elif fault=="reset_reason":obj["reason"]="reset_acknowledged"
    else:obj["anchor"]={"position":[0,0,0],"orientation":[0,0,0,1]}
    with pytest.raises(ValueError):decode_ack(json.dumps(obj).encode())


def test_missing_released_grip_lease_cancels_reset_continuity():
    r=ActionRig();r.stop_ready();r.refresh();assert r.state("b",True).accepted
    start=r.now
    for elapsed in (100*MS,200*MS):
        r.refresh(start+elapsed);r.rest()
        for kind,channel in (("tracking","left"),("tracking","right"),("focus","global"),("neutral","global")):
            assert r.state(kind,True,channel).accepted
        ack=r.state("b",True)
    assert not ack.accepted and ack.reason=="fresh_b_release_required"
    assert r.s._gesture_start is None


def test_authenticated_presentation_action_uses_exact_original_capture():
    r=ActionRig();shown=WirePresentation(r.ref,r.now,r.now+1000*MS)
    action=r.action("presentation",presented_frame=shown)
    assert decode_action(encode_action(action))==action
    assert r.send(action).accepted
    original=r.s.presentation
    r.refresh(r.now+499*MS,frame=False)
    assert r.send(r.action("presentation",presented_frame=shown)).accepted
    assert r.s.presentation==original
    r.refresh(r.now+MS,frame=False)
    ack=r.send(r.action("presentation",presented_frame=shown))
    assert not ack.accepted and ack.reason=="presentation_rejected"
    assert r.s._video_reason(r.s.presentation,r.now)=="video_stale"


def test_presentation_action_rejects_unknown_epoch_and_retired_session():
    r=ActionRig();shown=WirePresentation(replace(r.ref,epoch="unknown"),r.now,r.now+1000*MS)
    assert not r.send(r.action("presentation",presented_frame=shown)).accepted
    action=r.action("presentation",presented_frame=replace(shown,reference=r.ref))
    assert r.send(replace(action,stamp=replace(action.stamp,session_epoch="retired"))) is None


@pytest.mark.parametrize("kind,channel",(("tracking","left"),("focus","global")))
def test_coalesced_loss_and_recovery_cannot_preserve_a_grab(kind,channel):
    r=ActionRig();assert r.send(r.wire_grab()).accepted
    r.refresh()
    prior=r.states[(kind,channel)]
    action=r.action(kind,channel,pressed=True,edge_generation=prior[1]+2,edge_source_ns=r.now)
    assert r.send(action).accepted
    assert not r.s.channels["left"].grabbed and r.s.channels["left"].release_required


def test_coalesced_non_neutral_interval_cannot_preserve_reset_hold():
    r=ActionRig();r.stop_ready();r.refresh();assert r.state("b",True).accepted
    r.refresh()
    old=r.states[("neutral","global")]
    action=r.action("neutral",pressed=True,edge_generation=old[1]+2,edge_source_ns=r.now)
    assert r.send(action).accepted
    assert r.s.sticks_neutral and r.s._gesture_start is None
    r.refresh()
    assert r.state("b",True).reason=="fresh_b_release_required"
