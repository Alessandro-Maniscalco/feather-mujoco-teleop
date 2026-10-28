"""Real receiver callback with fake streams, and pinned SDK protobuf stats only."""
import ast
import asyncio
from collections import OrderedDict
from copy import deepcopy
from pathlib import Path
import pickle
from types import SimpleNamespace as NS
import time
import pytest
from teleop_v2 import loopback
from teleop_v2.media_receiver_trace import NativeReceiverTrace, receiver_stats


def original_callback(namespace):
    tree=ast.parse(Path(loopback.__file__).read_text())
    producer=next(n for n in tree.body if isinstance(n,ast.AsyncFunctionDef) and n.name=='_native_loop')
    callback=deepcopy(next(n for n in producer.body if isinstance(n,ast.FunctionDef) and n.name=='on_track'))
    callback.decorator_list=[]
    module=ast.parse('def build_callback():\n    unidentified_decodes_overflow=0\n    pass\n')
    module.body[0].body[1:]=[callback,ast.Return(value=ast.Name(id='on_track',ctx=ast.Load()))]
    ast.fix_missing_locations(module)
    exec(compile(module,loopback.__file__+'#original-on-track','exec'),namespace)
    return namespace['build_callback']()


@pytest.mark.parametrize('ending',['eos','sdk_error','consumer_error','retire'])
def test_actual_callback_preserves_last_original_and_task_terminal_outcomes(ending):
    async def scenario():
        trace=NativeReceiverTrace();release=asyncio.Event();delivered=[]
        event=NS(metadata=NS(frame_id=778,user_data=(2504699237446410).to_bytes(8,'big')),
            timestamp_us=29999999,frame=NS(width=1280,height=400))
        ref=NS(epoch='native-original',frame_id=778,profile_hash='profile')
        capture=NS(reference=ref,source=NS(original_ns=2504699237446410),left=NS(width=640,height=400),right=NS(width=640,height=400))
        class Stream:
            def __init__(self,*args,**kwargs):
                assert kwargs==dict(capacity=1,format='RGBA')
                self._task=asyncio.create_task(self.run());self.done=False
            async def run(self):
                await release.wait()
                if ending=='sdk_error':raise RuntimeError('SECRET_ENDPOINT_MUST_NOT_ESCAPE')
            def __aiter__(self):return self
            async def __anext__(self):
                if not self.done:self.done=True;return event
                await self._task;raise StopAsyncIteration
        retiring=[False]
        owner=NS(callbacks=NS(current=lambda _:not retiring[0]),retain=lambda *args:None,streams=[],tasks=[])
        counts=dict(raw_decoder_events=0,eligible_decoder_events=0,unique_eligible_decoder_frames=0)
        def handoff(name,value,prefix):
            assert value['reference'] is ref
            delivered.append(value)
            if ending=='consumer_error':raise ValueError('SECRET_ROOM_MUST_NOT_ESCAPE')
        namespace=dict(owners=[None,owner],generations=[1,1],rejected=lambda why:pytest.fail(why),
            rtc=NS(VideoStream=Stream,VideoBufferType=NS(RGBA='RGBA')),receiver_trace=trace,
            receiver_tracks=[],stop=NS(is_set=lambda:retiring[0]),asyncio=asyncio,counts=counts,
            gate=NS(resolve=lambda frame_id,original: capture),unidentified_decodes_overflow=0,
            unidentified_decodes=[],decode_timing=dict(first_unique_ns=None,last_unique_ns=None,max_unique_gap_ns=0),
            seen_decoded=OrderedDict(),time=time,handoff=handoff,channels={},subscribed=asyncio.Event())
        original_callback(namespace)(object(),object(),NS(identity='simulator'))
        for _ in range(5):await asyncio.sleep(0)
        before=trace.snapshot();state=before['streams'][0]
        assert state['last_received']['frame_id']==778
        assert state['last_received']['original_ns']==2504699237446410
        assert state['last_accepted']['reference']==vars(ref)
        assert state['received_events']==state['accepted_events']==1
        assert len(delivered)==1 and delivered[0]['capture_ns']==2504699237446410
        if ending=='retire':
            retiring[0]=True
            for task in owner.tasks:task.cancel()
        release.set()
        await asyncio.gather(*owner.tasks,return_exceptions=True)
        await asyncio.gather(*(stream._task for stream in owner.streams),return_exceptions=True)
        await asyncio.sleep(0)
        after=trace.snapshot();tasks=after['streams'][0]['tasks']
        assert tasks['consumer']['done'] and tasks['sdk_stream']['done']
        if ending=='retire':assert tasks['consumer']['cancelled'] and tasks['consumer']['retiring']
        elif ending=='consumer_error':assert tasks['consumer']['exception']['type']=='ValueError'
        elif ending=='sdk_error':
            assert tasks['consumer']['exception']['type']=='RuntimeError'
            assert tasks['sdk_stream']['exception']['type']=='RuntimeError'
        else:assert tasks['consumer']['exception'] is None
        assert 'SECRET_' not in repr(after)
        assert before['streams'][0]['tasks']['sdk_stream']['done'] is False
    asyncio.run(scenario())


def test_witness_has_fixed_stream_bound_and_fits_existing_telemetry_slot():
    trace=NativeReceiverTrace()
    assert [trace.subscribe() for _ in range(9)]==[0,1,2,3,None,None,None,None,None]
    value=trace.snapshot();assert value['subscriptions']==9 and value['omitted_streams']==5
    assert len(pickle.dumps(value))<16384
    trace.received(None,None);trace.accepted(None,None,None)


def test_pinned_sdk_eos_can_leave_existing_wait_pending_and_witness_distinguishes_it():
    from livekit.rtc.video_stream import VideoStream
    async def scenario():
        trace=NativeReceiverTrace();index=trace.subscribe();release=asyncio.Event()
        sdk=asyncio.create_task(release.wait());fake=NS(_task=sdk,_queue=asyncio.Queue())
        # Invoke the installed SDK method without any SDK/FFI constructor.
        consumer=asyncio.create_task(VideoStream.__anext__(fake))
        trace.watch(index,'sdk_stream',sdk,lambda:False)
        trace.watch(index,'consumer',consumer,lambda:False)
        await asyncio.sleep(0);release.set()
        await sdk
        await asyncio.sleep(0)
        state=trace.snapshot()['streams'][0]['tasks']
        assert state['sdk_stream']['done'] and state['sdk_stream']['exception'] is None
        assert not state['consumer']['done'] and not consumer.done()
        consumer.cancel()
        await asyncio.gather(consumer,return_exceptions=True)
    asyncio.run(scenario())


def test_supported_sdk_stats_whitelist_and_no_endpoint_identity():
    from livekit.rtc._proto import stats_pb2 as stats
    video=stats.RtcStats();video.inbound_rtp.stream.kind='video'
    video.inbound_rtp.inbound.frames_received=809;video.inbound_rtp.inbound.frames_decoded=729
    video.inbound_rtp.inbound.frames_dropped=80;video.inbound_rtp.received.packets_received=1234
    video.inbound_rtp.inbound.track_identifier='SECRET_TRACK'
    video.inbound_rtp.inbound.total_decode_time=float('nan')
    audio=stats.RtcStats();audio.inbound_rtp.stream.kind='audio'
    transport=stats.RtcStats();transport.transport.transport.ice_local_username_fragment='SECRET_ICE'
    async def get_stats():return [audio,transport,*([video]*9)]
    result=asyncio.run(receiver_stats(NS(get_stats=get_stats)))
    assert result['status']=='ok' and len(result['rows'])==4
    assert result['rows'][0]==dict(frames_received=809,frames_decoded=729,frames_dropped=80,packets_received=1234)
    assert 'SECRET_' not in repr(result)


@pytest.mark.parametrize('failure',['timeout','exception','cancel'])
def test_stats_failures_are_bounded_and_cancellation_is_not_masked(failure):
    async def get_stats():
        if failure=='exception':raise OSError('SECRET_CREDENTIAL')
        if failure=='cancel':raise asyncio.CancelledError()
        await asyncio.sleep(10)
    if failure=='cancel':
        with pytest.raises(asyncio.CancelledError):asyncio.run(receiver_stats(NS(get_stats=get_stats),.01))
    else:
        began=time.monotonic();result=asyncio.run(receiver_stats(NS(get_stats=get_stats),.01))
        assert time.monotonic()-began<1 and result['status']=='error'
        assert result['exception']['type']==('TimeoutError' if failure=='timeout' else 'OSError')
        assert 'SECRET_' not in repr(result)
