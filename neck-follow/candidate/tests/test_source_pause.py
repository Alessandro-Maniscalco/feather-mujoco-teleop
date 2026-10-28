"""Independent per-arm synthetic sampling suppression, never cached refresh."""
from dataclasses import replace
from pathlib import Path
import sys
import threading
import time
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from scripted_operator import ChannelTrajectory,ScriptedOperator
from teleop_v2.domain import GenerationStamp,FrameReference,PresentedFrame
from teleop_v2.mapping import GrabMapping,Pose
from teleop_v2.transport import decode_intent


def trajectory(start=0,window=None):
    pose=Pose((0.,0.,0.),(0.,0.,0.,1.))
    mapping=GrabMapping(pose,pose,((1.,0.,0.),(0.,1.,0.),(0.,0.,1.)))
    return ChannelTrajectory('sim','operator',GenerationStamp('session',1,0,'config','model',0,0),mapping,start,'z-ramp',True,window)


@pytest.mark.parametrize('time_ns,enabled',[(99,True),(100,False),(199,False),(200,True)])
def test_half_open_original_clock_interval(time_ns,enabled):
    assert trajectory(window=(100,200)).enabled_at(time_ns) is enabled


@pytest.mark.parametrize('window',[(1,1),(2,1),(-1,10),(False,1),(0,1_000_000_001),[1,2],(1,2,3)])
def test_invalid_or_unbounded_suppression_refuses(window):
    with pytest.raises(ValueError):trajectory(window=window)


def test_resume_evaluates_current_cumulative_pose_without_restart_or_replay():
    source=trajectory(window=(100_000_000,200_000_000))
    assert source.goal_at(200_000_000).position==trajectory().goal_at(200_000_000).position
    assert not replace(source,enabled=False).enabled_at(200_000_000)


@pytest.mark.parametrize('paused',['left','right'])
def test_actual_source_thread_suppresses_only_selected_arm_and_preserves_times(paused):
    now=time.monotonic_ns();window=(now+100_000_000,now+200_000_000)
    other='right' if paused=='left' else 'left'
    packets=[];resumed=threading.Event()
    def send(raw):
        value=decode_intent(raw);packets.append(value)
        if value.channel==paused and value.source_time_ns>=window[1]:resumed.set()
        return True
    source=ScriptedOperator(120,send=send)
    shown=PresentedFrame(FrameReference('capture',1,'profile'),now,now+2_000_000_000)
    try:
        source.configure({paused:trajectory(now,window),other:trajectory(now)},shown)
        assert resumed.wait(1),'source did not resume within test bound'
    finally:receipt=source.close()
    assert not receipt['alive'] and receipt['failure'] is None
    assert all(not window[0]<=p.source_time_ns<window[1] for p in packets if p.channel==paused)
    assert any(window[0]<=p.source_time_ns<window[1] for p in packets if p.channel==other)
    assert receipt['suppressed_sampling_ticks_ns'][paused]
    assert not receipt['suppressed_sampling_ticks_ns'][other] and receipt['suppressed_ticks_truncated']==0
    for channel in (paused,other):
        samples=[p for p in packets if p.channel==channel]
        assert all(a.source_time_ns<b.source_time_ns and a.sequence<b.sequence for a,b in zip(samples,samples[1:]))
    last=next(p for p in packets if p.channel==paused and p.source_time_ns>=window[1])
    assert last.position==trajectory(now).goal_at(last.source_time_ns).position
