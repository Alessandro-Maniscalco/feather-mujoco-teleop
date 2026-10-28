"""Actual JSON/authenticated dispatcher, virtual observations; no plant claim."""
from dataclasses import replace
import json
import pytest
from teleop_v2.actions import ActionDispatcher,WirePresentation,encode_action,decode_action
from teleop_v2.body_inputs import BodyControls,BodyInputPolicy,BodyInputGate
from teleop_v2.domain import MS
from test_enable_actions import OperationRig

NEUTRAL=BodyControls((0.,0.),(0.,0.),False,False)
MOVING=BodyControls((1.,-1.),(0.,-1.),True,True)


class BodyRig(OperationRig):
    def __init__(self):
        super().__init__();self.gate=BodyInputGate(BodyInputPolicy(.2,.4,.02),'xr')
        self.calls=[];self.continuity=((0,0),(0,0));self.ready=(True,True)
        self.dispatcher=ActionDispatcher(self.s,select=lambda *a:None,
            operation_handler=self.operation,body_handler=self.body)
        self.enable();self.refresh(self.now+MS);self.heartbeat_inputs()
        assert self.send(self.action('calibrate')).accepted
    def context(self):
        s=self.s
        return (s.session_epoch,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision)
    def body(self,action,source,frame,now_ns,ready,continuity):
        self.calls.append(action);self.continuity=continuity;self.ready=ready
        return self.gate.update(action.body_controls,source,action.sequence,now_ns,
            context=self.context(),base_ready=ready[0],torso_ready=ready[1],continuity=continuity)
    def sample(self):
        allowed=self.s.operator_enabled and self.s.calibrated and not self.s.stop_latched
        return self.gate.sample(self.now,context=self.context(),
            base_ready=allowed and self.ready[0],torso_ready=allowed and self.ready[1],continuity=self.continuity)
    def body_action(self,controls=NEUTRAL):
        self.refresh(self.now+10*MS);self.heartbeat_inputs()
        return self.action('body',presented_frame=WirePresentation(self.ref,self.now,self.now+100*MS),body_controls=controls)
    def acquire(self):
        assert self.send(self.body_action()).accepted
        assert self.send(self.body_action(MOVING)).accepted


def test_wire_to_owner_produces_correct_full_size_signed_si_intent():
    r=BodyRig();r.acquire();v=r.sample()
    assert (v.forward_m_s,v.yaw_rad_s,v.lift_m_s)==(.2,-.4,.02)
    assert v.source.original==r.calls[-1].source_time_ns
    assert decode_action(encode_action(r.calls[-1]))==r.calls[-1]
    assert r.send(r.body_action()).accepted
    assert not r.sample().base_active and not r.sample().torso_active


@pytest.mark.parametrize('fault',['preview','robot','epoch','config','model','calibration','sequence','source','frame'])
def test_wrong_identity_time_or_presentation_cannot_reach_body_owner(fault):
    r=BodyRig();r.acquire();action=r.body_action(MOVING);count=len(r.calls);kwargs={}
    if fault=='preview':kwargs['authenticated_participant']='preview'
    elif fault=='robot':action=replace(action,robot_id='other')
    elif fault=='epoch':action=replace(action,stamp=replace(action.stamp,session_epoch='old'))
    elif fault in ('config','model'):action=replace(action,stamp=replace(action.stamp,**{fault+'_hash':'old'}))
    elif fault=='calibration':action=replace(action,stamp=replace(action.stamp,calibration_revision=action.stamp.calibration_revision+1))
    elif fault=='sequence':action=replace(action,sequence=1,action_id='replayed')
    elif fault=='source':action=replace(action,source_time_ns=r.now-200*MS,presented_frame=replace(action.presented_frame,presented_ns=r.now-200*MS))
    elif fault=='frame':action=replace(action,presented_frame=replace(action.presented_frame,reference=replace(r.ref,frame_id=999)))
    ack=r.send(action,**kwargs)
    assert ack is None or not ack.accepted
    assert len(r.calls)==count


def test_stop_and_disable_retract_and_prevent_old_body_intent():
    r=BodyRig();r.acquire();assert r.sample().base_active
    assert r.state('b',True).accepted
    assert not r.sample().base_active
    ack=r.send(r.body_action(MOVING));assert not ack.accepted


def test_source_expiry_not_refreshed_by_other_actions():
    r=BodyRig();r.acquire();original=r.sample().source.original
    for _ in range(4):
        r.refresh(r.now+50*MS);r.heartbeat_inputs()
    assert r.now-original==200*MS and not r.sample().base_active


@pytest.mark.parametrize('kind',['focus','tracking'])
def test_coalesced_loss_recovery_token_cancels_held_body_channel(kind):
    r=BodyRig();r.acquire();assert r.sample().base_active
    action=r.body_action(MOVING)
    channel='global' if kind=='focus' else 'left'
    prior=r.states[(kind,channel)]
    r.now+=MS
    # Recovery is the next delivered state; loss itself was superseded.
    recovered=r.action(kind,channel,pressed=True,edge_generation=prior[1]+2,edge_source_ns=r.now)
    assert r.send(recovered).accepted
    r.states[(kind,channel)]=(True,prior[1]+2,r.now)
    assert r.send(action).accepted
    assert not r.sample().base_active
    assert r.sample().torso_active is (kind=='tracking')
    r.acquire();assert r.sample().base_active


@pytest.mark.parametrize('field,value',[('left_stick',[True,0]),('left_stick',[1.001,0]),
    ('right_stick',[0]),('l3',1),('r3',None),('extra',True)])
def test_malformed_body_payload_rejects_before_authority(field,value):
    r=BodyRig();raw=json.loads(encode_action(r.body_action()))
    raw['payload']['controls'][field]=value
    with pytest.raises(ValueError):decode_action(json.dumps(raw).encode())


def test_stale_feedback_rejected_even_with_fresh_input_and_presentation():
    r=BodyRig();r.acquire();action=r.body_action(MOVING);count=len(r.calls)
    r.now+=251*MS
    r.refresh(r.now,channels=());r.dispatcher.tick(r.now);r.heartbeat_inputs()
    action=replace(action,source_time_ns=r.now,presented_frame=WirePresentation(r.ref,r.now,r.now+100*MS))
    ack=r.send(action)
    assert not ack.accepted and ack.reason=='body_feedback_unavailable'
    assert len(r.calls)==count
