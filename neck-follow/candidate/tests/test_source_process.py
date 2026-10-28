"""Owned local source IPC only; synthetic ACKs grant no actuator authority."""
from dataclasses import dataclass
import os
from pathlib import Path
import queue
import signal
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from scripted_actions import ActionBootstrap,ScriptedActions
from scripted_operator import ChannelInput,ChannelTrajectory
from source_process import ProcessActions,ProcessOperator
from teleop_v2.actions import WireAck,WirePresentation,decode_action,encode_ack
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.shared_slot import SharedFlag
from teleop_v2.domain import FrameReference,GenerationStamp
from teleop_v2.mapping import Pose,GrabMapping
from teleop_v2.transport import decode_intent


STAMP=GenerationStamp("session",0,0,"config","model",0,0)
BOOTSTRAP=ActionBootstrap("sim","operator","simulator","local-monotonic",STAMP,(0,0))
POSE=Pose((.4,.2,.8),(0.,0.,0.,1.))


@dataclass(frozen=True)
class CaptureSender:
    channel:object
    ready:object=None
    def __call__(self,raw):
        try:self.channel.put_nowait(raw);return True
        except queue.Full:return False


def drain(channel):
    rows=[]
    for _ in range(128):
        try:rows.append(channel.get_nowait())
        except queue.Empty:break
    return rows


def echo(client,channel,rows,*,sender="simulator"):
    for raw in drain(channel):
        action=decode_action(raw);rows.append((raw,action))
        is_grab=action.action_type=="begin_grab"
        ack=WireAck(action.action_type,action.action_id,action.sequence,action.robot_id,action.participant_id,
            action.channel,True,"synthetic_echo",time.monotonic_ns(),action.stamp,(0,0),
            POSE if is_grab else None,9 if is_grab else None,
            action.presented_frame.reference if is_grab else None)
        assert client.offer_ack({"kind":"ack","participant_id":sender,"data":encode_ack(ack)})
    client.refresh()


def until(predicate,work,timeout=3):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        work()
        if predicate():return
        time.sleep(.003)
    raise AssertionError("owned source deadline")


def test_action_process_preserves_original_edges_commands_frames_and_ack_only_grants(monkeypatch):
    output=AtomicPipeQueue(128);client=ProcessActions(BOOTSTRAP,CaptureSender(output));rows=[]
    try:
        edge=time.monotonic_ns()
        shown=WirePresentation(FrameReference("capture",1,"profile"),edge,edge+5_000_000_000)
        client.set_presentation(shown)
        for kind,side in (("tracking","left"),("tracking","right"),("grip","left"),("focus","global"),("neutral","global")):
            assert client.set_state(kind,side,True,source_ns=edge)
        until(lambda:client.snapshot.state("grip","left") is not None and client.snapshot.presentation_ready(time.monotonic_ns()),
              lambda:echo(client,output,rows))
        # Replay one complete child source sample through the unchanged core
        # with its exact clock/sequence/UUID inputs: every wire byte must match.
        grouped={}
        for raw,action in rows:grouped.setdefault(action.source_time_ns,[]).append((raw,action))
        sample=next(group for group in grouped.values() if len(group)==8 and
                    all(a.pressed for _,a in group if a.action_type=="tracking"))
        direct_packets=[]
        direct=ScriptedActions(BOOTSTRAP,lambda raw:direct_packets.append(raw) or True,autostart=False)
        direct.set_presentation(shown)
        for kind,side in (("tracking","left"),("tracking","right"),("grip","left"),("focus","global"),("neutral","global")):
            direct.set_state(kind,side,True,source_ns=edge)
        from types import SimpleNamespace
        identities=iter(a.action_id for _,a in sample)
        with monkeypatch.context() as patch:
            patch.setattr("scripted_actions.uuid4",lambda:SimpleNamespace(hex=next(identities)))
            direct._sequences={direct._stream(a.action_type,a.channel):a.sequence-1 for _,a in sample}
            direct.sample(sample[0][1].source_time_ns)
        assert direct_packets==[raw for raw,_ in sample]
        direct.close()
        assert client.snapshot.authority("left",time.monotonic_ns()) is None
        requested=time.monotonic_ns()
        identity=client.request_grab("left",shown,(0.,0.,0.),(1.,0.,0.),source_ns=requested)
        assert identity
        until(lambda:client.snapshot.authority("left",time.monotonic_ns()) is not None,
              lambda:echo(client,output,rows))
        grant=client.snapshot.authority("left",time.monotonic_ns())
        action=next(a for _,a in rows if a.action_id==identity)
        assert action.source_time_ns==requested and action.selection.grip_edge_source_ns==edge
        assert action.presented_frame==shown and grant.anchor==POSE and grant.observation_sequence==9
        assert all(a.edge_source_ns==edge for _,a in rows if a.action_type=="grip")
        assert all(a.presented_frame==shown for _,a in rows if a.action_type=="presentation")
        # A stopped source owns no parent-held mutex. New negative input takes
        # authority away without waiting for the child to consume it.
        os.kill(client.process.pid,signal.SIGSTOP)
        started=time.monotonic()
        client.set_state("grip","left",False)
        for _ in range(100):client.refresh()
        assert time.monotonic()-started<.1
        assert client.snapshot.authority("left",time.monotonic_ns()) is None
        os.kill(client.process.pid,signal.SIGCONT)
    finally:
        receipt=client.close();output.close()
    assert receipt["source_exit_code"]==0 and not receipt["source_forced"] and not receipt["alive"]


def test_stopped_action_source_snapshot_expires_and_forced_close_is_owned_and_bounded():
    output=AtomicPipeQueue(128);client=ProcessActions(BOOTSTRAP,CaptureSender(output));rows=[]
    try:
        now=time.monotonic_ns()
        shown=WirePresentation(FrameReference("capture",1,"profile"),now,now+5_000_000_000)
        client.set_presentation(shown)
        until(lambda:client.snapshot.presentation_ready(time.monotonic_ns()),lambda:echo(client,output,rows))
        os.kill(client.process.pid,signal.SIGSTOP)
        time.sleep(.22)
        assert not client.snapshot.presentation_ready(time.monotonic_ns())
        start=time.monotonic();receipt=client.close()
        assert time.monotonic()-start<3
        assert receipt["source_forced"] and not receipt["alive"] and receipt["source_pid"]==client.process.pid
    finally:
        if not client.closed:client.close()
        output.close()


def test_operator_process_preserves_source_sequences_goal_and_original_presentation():
    output=AtomicPipeQueue(128);operator=ProcessOperator(sender=CaptureSender(output));rows=[]
    try:
        now=time.monotonic_ns()
        shown=WirePresentation(FrameReference("capture",1,"profile"),now,now+5_000_000_000)
        operator.configure({side:ChannelInput("sim","operator",STAMP,POSE,True) for side in ("left","right")},shown)
        until(lambda:len(rows)>=8,lambda:rows.extend(drain(output)))
        parsed=[decode_intent(raw) for raw in rows]
        for side in ("left","right"):
            packets=[p for p in parsed if p.channel==side]
            assert all(a.source_time_ns<b.source_time_ns and a.sequence<b.sequence for a,b in zip(packets,packets[1:]))
            assert all(p.position==POSE.position and p.presented_ns==now and p.frame_id==1 for p in packets)
        os.kill(operator.process.pid,signal.SIGSTOP)
        started=time.monotonic()
        for _ in range(100):operator.configure({},shown);operator.refresh()
        assert time.monotonic()-started<.1
        os.kill(operator.process.pid,signal.SIGCONT)
    finally:
        receipt=operator.close();output.close()
    assert receipt["source_exit_code"]==0 and receipt["failure"] is None and not receipt["alive"]


def test_authenticated_transport_gate_defers_sampling_and_never_restamps_expired_commands():
    output=AtomicPipeQueue(128);ready=SharedFlag()
    client=ProcessActions(BOOTSTRAP,CaptureSender(output,ready))
    rows=[]
    try:
        requested=time.monotonic_ns()
        identity=client.request_stop(source_ns=requested)
        assert identity
        time.sleep(.25)
        assert not drain(output) and client.snapshot.sent==0 and client.sample_ns is None
        ready.set()
        until(lambda:client.snapshot.sent>=7,lambda:echo(client,output,rows))
        assert not any(action.action_id==identity for _,action in rows)
        assert client.snapshot.local_command_rejected==1 and client.snapshot.send_offer_rejected==0
    finally:
        receipt=client.close();output.close()
    assert not receipt["source_forced"] and receipt["failure"] is None


def test_parent_capacity_counters_are_separate_from_unsampled_child_counters():
    output=AtomicPipeQueue(128);ready=SharedFlag()
    client=ProcessActions(BOOTSTRAP,CaptureSender(output,ready))
    try:
        for _ in range(32):assert client.request_calibrate() is not None
        assert client.request_calibrate() is None
        for _ in range(128):assert client.offer_ack({"kind":"ack","data":b"unparsed-local-envelope"})
        assert not client.offer_ack({"kind":"ack","data":b"unparsed-local-envelope"})
        counters=client.counters_snapshot()
        assert counters["sample_ns"] is None
        assert counters["child"]["send_offer_rejected"]==0
        assert counters["parent"]["command_offer_rejected"]==1
        assert counters["parent"]["ack_offer_rejected"]==1
    finally:
        receipt=client.close();output.close()
    assert receipt["parent_counters"]["ack_offer_rejected"]==1
    assert not receipt["source_forced"]


def test_operator_counters_require_actual_fresh_source_cycle_and_expose_send_rejection():
    output=AtomicPipeQueue(1);ready=SharedFlag()
    operator=ProcessOperator(sender=CaptureSender(output,ready))
    try:
        now=time.monotonic_ns()
        shown=WirePresentation(FrameReference("capture",1,"profile"),now,now+5_000_000_000)
        operator.configure({"left":ChannelInput("sim","operator",STAMP,POSE,True)},shown)
        time.sleep(.08)
        assert operator.counters_snapshot()["sample_ns"] is None
        ready.set()
        until(lambda:operator.counters_snapshot()["send_offer_rejected"]>=1,lambda:None)
        counters=operator.counters_snapshot()
        assert counters["sample_ns"]>=now and counters["sent"]==1
        os.kill(operator.process.pid,signal.SIGSTOP)
        time.sleep(.03)
        frozen=operator.counters_snapshot()
        time.sleep(.03)
        assert operator.counters_snapshot()==frozen
        os.kill(operator.process.pid,signal.SIGCONT)
    finally:
        receipt=operator.close();output.close()
    assert receipt["counters_snapshot"]["send_offer_rejected"]>=1


def test_operator_child_evaluates_ack_mapping_at_original_samples_without_owner_updates():
    output=AtomicPipeQueue(128);operator=ProcessOperator(sender=CaptureSender(output));rows=[]
    try:
        acquired=time.monotonic_ns()
        shown=WirePresentation(FrameReference("capture",7,"profile"),acquired,acquired+5_000_000_000)
        # Nonidentity basis plus an attachment exercises the complete existing
        # mapping. Configuration is sent once; only the source advances time.
        mapping=GrabMapping(POSE,Pose((0.,0.,0.),(0.,0.,0.,1.)),
            ((1.,0.,0.),(0.,0.,-1.),(0.,1.,0.)),(.01,.02,.03))
        trajectory=ChannelTrajectory("sim","operator",STAMP,mapping,acquired,"z-ramp",True)
        operator.configure({side:trajectory for side in ("left","right")},shown)
        until(lambda:len(rows)>=12,lambda:rows.extend(drain(output)))
        parsed=[decode_intent(raw) for raw in rows]
        for side in ("left","right"):
            packets=[p for p in parsed if p.channel==side]
            assert len(packets)>=5
            for packet in packets:
                elapsed=(packet.source_time_ns-acquired)/1e9
                expected=mapping.goal(Pose((0.,0.,.002*elapsed),(0.,0.,0.,1.)))
                assert packet.position==expected.position and packet.orientation==expected.orientation
                assert packet.presented_ns==acquired and packet.frame_id==7
            assert all(a.source_time_ns<b.source_time_ns and a.position[1]>b.position[1]
                for a,b in zip(packets,packets[1:]))
    finally:
        receipt=operator.close();output.close()
    assert receipt["source_exit_code"]==0 and not receipt["source_forced"] and receipt["failure"] is None


def test_controller_trajectory_refuses_pre_acquisition_samples_and_unknown_waveforms():
    import pytest
    mapping=GrabMapping(POSE,Pose((0.,0.,0.),(0.,0.,0.,1.)),((1.,0.,0.),(0.,1.,0.),(0.,0.,1.)))
    trajectory=ChannelTrajectory("sim","operator",STAMP,mapping,100,"z-ramp",True)
    assert trajectory.goal_at(100)==POSE
    with pytest.raises(ValueError,match="precedes acquisition"):trajectory.goal_at(99)
    for pattern in ("unknown",None,1):
        with pytest.raises(ValueError,match="waveform"):
            ChannelTrajectory("sim","operator",STAMP,mapping,100,pattern,True)


def test_source_time_follows_atomic_configuration_snapshot_after_delayed_lock():
    # Force configuration to become visible between the old pre-lock clock
    # read and input acquisition. The emitted sample may not predate its ACK.
    from threading import Event
    from scripted_operator import ScriptedOperator
    class Barrier:
        def __init__(self):self.entered,self.release=Event(),Event()
        def __enter__(self):
            self.entered.set()
            assert self.release.wait(1)
        def __exit__(self,*args):pass
    output=AtomicPipeQueue(128);ready=SharedFlag()
    operator=ScriptedOperator(send=CaptureSender(output,ready));barrier=Barrier();rows=[]
    try:
        operator.lock=barrier
        ready.set()
        assert barrier.entered.wait(1)
        acquired=time.monotonic_ns()
        mapping=GrabMapping(POSE,Pose((0.,0.,0.),(0.,0.,0.,1.)),((1.,0.,0.),(0.,1.,0.),(0.,0.,1.)))
        operator.channels={'left':ChannelTrajectory('sim','operator',STAMP,mapping,acquired,'z-ramp',True)}
        operator.presentation=WirePresentation(FrameReference('capture',1,'profile'),acquired,acquired+5_000_000_000)
        barrier.release.set()
        until(lambda:bool(rows) or operator.failure is not None,lambda:rows.extend(drain(output)))
        assert operator.failure is None
        assert rows and all(decode_intent(raw).source_time_ns>=acquired for raw in rows)
    finally:
        barrier.release.set();receipt=operator.close();output.close()
    assert not receipt['alive']
