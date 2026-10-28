"""Execute the real producer finalizer with original late-drain counter changes."""
import ast
import asyncio
from copy import deepcopy
import json
from pathlib import Path
import pickle
from types import SimpleNamespace
import pytest
from teleop_v2 import loopback
from teleop_v2.media_receiver_trace import NativeReceiverTrace


def original_finalizer(namespace):
    """Execute the unchanged finalbody; every external dependency is explicit."""
    tree=ast.parse(Path(loopback.__file__).read_text())
    producer=next(n for n in tree.body if isinstance(n,ast.AsyncFunctionDef)and n.name=='_native_loop')
    finalizers=[n.finalbody for n in producer.body if isinstance(n,ast.Try)and n.finalbody]
    assert len(finalizers)==1
    wrapper=ast.parse('async def run_original_finalizer():'+chr(10)+'    pass'+chr(10))
    wrapper.body[0].body=deepcopy(finalizers[0]);ast.fix_missing_locations(wrapper)
    exec(compile(wrapper,loopback.__file__+'#original-finalizer','exec'),namespace)
    return namespace['run_original_finalizer']


@pytest.mark.parametrize('pixel_evidence',[False,True])
@pytest.mark.parametrize('late_changes,elapsed_ns', [(True,30_862_584),
    (True,350_000_000),(False,350_000_000)])
def test_live_native_publishes_actual_final_counters_after_all_draining(late_changes,elapsed_ns,pixel_evidence):
    fixture=json.loads((Path(__file__).parent/'fixtures/native-terminal386-v1.json').read_text())
    before=fixture['before'];counts=deepcopy(before['native']);rejections=deepcopy(before['rejections'])
    terminal=fixture['final'];finished=before['sample_ns']+elapsed_ns;clock=[finished];closed=[]
    phase=[];expected_phase=(['pixels']if pixel_evidence else[])+['rooms','native','trace']
    def now():value=clock[0];clock[0]+=1000;return value
    class Slot:
        value=deepcopy(before)
        def put_nowait(self,value):
            assert phase==expected_phase
            self.value=pickle.loads(pickle.dumps(value,protocol=5))
    slot=Slot()
    async def close_rooms(_):
        if late_changes:
            counts.update(terminal['counts']);rejections.update(terminal['rejections'])
        phase.append('rooms')
    def native_close(_):phase.append('native')
    def save_trace(_):phase.append('trace')
    def offer(_,value):closed.append(pickle.loads(pickle.dumps(value,protocol=5)));return True
    namespace=dict(close_room_owners=close_rooms,owners=[],native=SimpleNamespace(close=native_close),
        publish_trace=SimpleNamespace(save_after_close=save_trace),
        cfg={'control_publish_trace_path':'unused','video_max_bitrate':8_000_000},
        time=SimpleNamespace(monotonic_ns=now),channels={'status':object(),'telemetry':slot},
        _offer_latest=offer,reject_counts=rejections,counts=counts,codecs=[],video_counters=[],decode_timing={},
        unidentified_decodes=[],unidentified_decodes_overflow=0,operator_link=None,receiver_trace=NativeReceiverTrace(),receiver_video_stats=[],
        pixel_writer=SimpleNamespace(close=lambda:phase.append('pixels'))if pixel_evidence else None)
    asyncio.run(original_finalizer(namespace)())
    assert len(closed)==1 and closed[0]['kind']=='closed'
    assert slot.value['native']==closed[0]['counts']==counts
    assert slot.value['rejections']==closed[0]['rejections']==rejections
    assert finished<=slot.value['sample_ns']<=closed[0]['original_ns']
    assert closed[0]['original_ns']-slot.value['sample_ns']<=200_000_000
    # Closed original bytes cannot alias later mutable producer dictionaries.
    counts['actions_sent']+=1
    assert slot.value['native']==closed[0]['counts']


@pytest.mark.parametrize('pixel_evidence',[False,True])
@pytest.mark.parametrize('late_changes',[False,True])
def test_real_pixel_queue_owned_task_drain_and_terminal_ipc(tmp_path,monkeypatch,pixel_evidence,late_changes):
    """Real finalizer, disk writer, room ownership and IPC; no native/network/GPU."""
    import os
    from teleop_v2 import image_detail
    from teleop_v2.atomic_queue import AtomicPipeQueue
    from teleop_v2.control_publish_trace import ControlPublishTrace
    from teleop_v2.decoded_rgb import DecodedRgb
    from teleop_v2.domain import FrameReference,SourceTime
    from teleop_v2.media import Capture,EyeGeometry
    from teleop_v2.rendering import RenderedFrame
    from teleop_v2.shared_slot import LatestSharedSlot
    from teleop_v2.transport import LiveKitOwner,NativeProcessOwner,close_room_owners

    fixture=json.loads((Path(__file__).parent/'fixtures/native-terminal386-v1.json').read_text())
    before=fixture['before'];counts=deepcopy(before['native']);rejections=deepcopy(before['rejections'])
    # An old heartbeat must not be re-used even when no late counters changed.
    clock=[before['sample_ns']+350_000_000];events=[];dispose_times=[];pixel_state=[]
    def now():value=clock[0];clock[0]+=1000;return value
    monkeypatch.setattr(image_detail,'time',SimpleNamespace(monotonic_ns=now))
    writer=None;pixel_release=None
    plan=dict(schema='motor-off-chart-capture-v1',chart_sha256=image_detail.CHART_SHA256,
        criteria_sha256=image_detail.CRITERIA_SHA256,frame_ids=list(image_detail.FRAME_IDS),
        maximum_elapsed_ns=image_detail.MAXIMUM_ELAPSED_NS)
    originals={}
    if pixel_evidence:
        import threading
        entered=threading.Event();pixel_release=threading.Event()
        write_pixels=image_detail.PixelWriter._run
        def queued_until_close(self):
            entered.set()
            if not pixel_release.wait(2):
                self.fail('controlled writer release missing');return
            write_pixels(self)
        monkeypatch.setattr(image_detail.PixelWriter,'_run',queued_until_close)
        writer=image_detail.PixelWriter(tmp_path/'pixels',plan,('renderer','native'))
        assert entered.wait(2)
        for number in image_detail.FRAME_IDS:
            original=before['sample_ns']+number
            left=(1.,0.,0.,-.06,0.,1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.)
            right=list(left);right[3]=.06
            capture=Capture(FrameReference('original-capture',number,'profile'),
                SourceTime('robot',original,original,original+1_000_000_000,original),
                'model','measured-camera',EyeGeometry(640,400,400.,400.,320.,200.),
                EyeGeometry(640,400,400.,400.,320.,200.),left,tuple(right))
            rgb=image_detail.chart_rgb();pixels=image_detail.rgba(rgb)
            witness=image_detail.MotorOffWitness(original,number,False,False,'disabled',(0.,)*23)
            rendered=RenderedFrame(capture,rgb,1280,400,original+10,original+20,0.,witness)
            decoded=DecodedRgb(capture,pixels,1280,400,original+30)
            assert writer.offer('renderer',rendered,{'submitted_ns':original+21})
            assert writer.offer('native',decoded)
            originals[number]=(original,pixels)
        def close_pixels():
            assert writer.queue.qsize()==6
            released=[]
            def release_after_stop():
                if writer.stop.wait(2):released.append(True);pixel_release.set()
            releaser=threading.Thread(target=release_after_stop)
            releaser.start()
            try:state=writer.close()
            finally:
                pixel_release.set();releaser.join(2)
                assert not releaser.is_alive()
            assert released==[True]
            pixel_state.append(deepcopy(state))
            assert state['writer_closed']and state['complete']and state['failures']==[]
            events.append('pixels')
        pixel_owner=SimpleNamespace(close=close_pixels)
    else:pixel_owner=None

    telemetry=LatestSharedSlot(65536);status=AtomicPipeQueue(maxsize=16)
    telemetry.put_nowait(deepcopy(before))
    trace=ControlPublishTrace();trace_path=tmp_path/'control-publish-spans.json'
    codecs=['video/H264'];video_counters=[{'frames_sent':142}]
    timing={'last_unique_ns':before['sample_ns']};unknown=[{'observed_ns':before['sample_ns']-1}]
    link=SimpleNamespace(counts={'confirmations':7})
    owners=[]
    class Handle:
        def __init__(self,index):self.index=index;self.disposed=False
        def dispose(self):
            assert not self.disposed and all(not owner.callbacks.active for owner in owners)
            self.disposed=True;events.append(('handle',self.index))
    class Room:
        _local_participant=None;remote_participants={}
        def __init__(self,index):self.index=index;self._ffi_handle=Handle(index)
        async def disconnect(self):
            assert all(not owner.callbacks.active for owner in owners)
            assert all(task.done()for task in owners[self.index].tasks)
            events.append(('room',self.index))
    class Stream:
        async def aclose(self):events.append('stream')
    class Source:
        async def aclose(self):
            assert 'room_disconnected'in owners[0].phases
            events.append('source')
    owners.extend(LiveKitOwner(Room(index))for index in range(2))
    owners[1].streams.append(Stream());owners[0].sources.append(Source())
    native=NativeProcessOwner.__new__(NativeProcessOwner)
    native.pid=os.getpid();native.closed=False
    def dispose():
        assert all('owned_handles_released'in owner.phases for owner in owners)
        dispose_times.append(now());events.append('native')
    native.client=SimpleNamespace(_ffi_lib=SimpleNamespace(livekit_ffi_dispose=dispose))
    def save_trace(path):
        assert native.closed and events[-1]=='native'
        trace.save_after_close(path);events.append('trace')
    namespace=dict(close_room_owners=close_room_owners,owners=owners,native=native,
        publish_trace=SimpleNamespace(save_after_close=save_trace),pixel_writer=pixel_owner,
        cfg={'control_publish_trace_path':str(trace_path),'video_max_bitrate':8_000_000},
        time=SimpleNamespace(monotonic_ns=now),channels={'status':status,'telemetry':telemetry},
        _offer_latest=loopback._offer_latest,reject_counts=rejections,counts=counts,
        codecs=codecs,video_counters=video_counters,decode_timing=timing,
        unidentified_decodes=unknown,unidentified_decodes_overflow=0,operator_link=link,receiver_trace=NativeReceiverTrace(),receiver_video_stats=[])
    async def scenario():
        started=asyncio.Event()
        async def draining_sender():
            started.set()
            try:await asyncio.Event().wait()
            finally:
                assert all(not owner.callbacks.active for owner in owners)
                if late_changes:
                    counts.update(fixture['final']['counts'])
                    rejections.update(fixture['final']['rejections'])
                trace.record('send_actions',before['sample_ns']-2,before['sample_ns']-1,
                    now(),0,100,0,True,1)
                events.append('late_drain')
        task=asyncio.create_task(draining_sender());owners[1].tasks.append(task)
        await started.wait()
        await original_finalizer(namespace)()
        assert task.done()and task.cancelled()
    try:
        asyncio.run(scenario())
        terminal=telemetry.get_nowait()
        # put_nowait freezes bytes; the real pipe feeder remains asynchronous.
        # Wait once for readability, then read once. This observer deadline
        # neither renews terminal timestamps nor changes an owner timing bound.
        import select
        descriptor=status._queue._reader.fileno()
        assert select.select([descriptor],[],[],1)[0]==[descriptor]
        closed=status.get_nowait()
        assert terminal['sample_ns']>dispose_times[0]>before['sample_ns']+350_000_000
        assert terminal['sample_ns']<=closed['original_ns']
        assert closed['original_ns']-terminal['sample_ns']<=200_000_000
        expected=fixture['final']['counts']if late_changes else before['native']
        assert terminal['native']==closed['counts']==expected
        assert terminal['rejections']==closed['rejections']==rejections
        assert closed['kind']=='closed'and closed['cleanup_phases']==[owner.phases for owner in owners]
        assert all(owner.closed and 'owned_handles_released'in owner.phases for owner in owners)
        assert events.index('late_drain')<events.index('native')<events.index('trace')
        if pixel_evidence:
            assert events[0]=='pixels'
            saved=json.loads((tmp_path/'pixels/pixels.json').read_text())
            assert saved['complete']and saved['writer_closed']and saved['failures']==[]and saved['overflow']==0
            assert len(saved['records'])==6 and len(pixel_state)==1
            for row in saved['records']:
                number=row['metadata']['capture']['reference']['frame_id']
                original,pixels=originals[number]
                assert row['metadata']['capture']['source']=={'clock_epoch':'robot','original_ns':str(original)}
                assert (tmp_path/'pixels'/row['file']).read_bytes()==pixels
                assert row['observed_ns']<terminal['sample_ns']
                if row['stage']=='renderer':
                    assert row['motor_off']['original_ns']==original
                    assert row['render_started_ns']==original+10 and row['render_finished_ns']==original+20
                else:assert row['decode_ns']==original+30
        else:assert not(tmp_path/'pixels').exists()
        spans=json.loads(trace_path.read_text())
        assert len(spans['rows'])==1
        assert spans['rows'][0][1:3]==[before['sample_ns']-2,before['sample_ns']-1]
        assert spans['rows'][0][3]<terminal['sample_ns']
        frozen=deepcopy(closed)
        counts['actions_sent']+=1;rejections['later']=1;codecs.append('later')
        video_counters[0]['frames_sent']+=1;timing['last_unique_ns']+=1;unknown[0]['observed_ns']+=1
        link.counts['confirmations']+=1
        assert closed==frozen and terminal['native']==frozen['counts']
    finally:
        if pixel_release is not None:pixel_release.set()
        if writer is not None and writer.thread.is_alive():
            writer.stop.set();writer.thread.join(2)
            assert not writer.thread.is_alive()
        telemetry.close();status.close()


@pytest.mark.parametrize('failure',['pixels','rooms','native','trace','telemetry'])
def test_failed_finalization_never_publishes_a_clean_closed_record(failure):
    events=[];closed=[];telemetry=[]
    def step(name):
        events.append(name)
        if name==failure:raise OSError('controlled '+name+' failure')
    async def rooms(_):step('rooms')
    def sample(value):step('telemetry');telemetry.append(value)
    namespace=dict(close_room_owners=rooms,owners=[],
        pixel_writer=SimpleNamespace(close=lambda:step('pixels')),
        native=SimpleNamespace(close=lambda _:step('native')),
        publish_trace=SimpleNamespace(save_after_close=lambda _:step('trace')),
        cfg={'control_publish_trace_path':'unused','video_max_bitrate':8_000_000},
        time=SimpleNamespace(monotonic_ns=lambda:1000),
        channels={'status':object(),'telemetry':SimpleNamespace(put_nowait=sample)},
        _offer_latest=lambda _,value:closed.append(value),reject_counts={},counts={},
        codecs=[],video_counters=[],decode_timing={},unidentified_decodes=[],
        unidentified_decodes_overflow=0,operator_link=None,receiver_trace=NativeReceiverTrace(),receiver_video_stats=[])
    with pytest.raises(OSError,match='controlled '+failure+' failure'):
        asyncio.run(original_finalizer(namespace)())
    assert events==['pixels','rooms','native','trace','telemetry'][:events.index(failure)+1]
    assert closed==[]and telemetry==[]


@pytest.mark.parametrize('failed_index',[0,1])
def test_real_room_failure_fences_both_owners_without_native_dispose_or_terminal_receipt(failed_index):
    import os
    from teleop_v2.transport import LiveKitOwner,NativeProcessOwner,close_room_owners
    events=[];owners=[];terminal=[]
    class Room:
        _local_participant=None;remote_participants={}
        def __init__(self,index):
            self.index=index
            self._ffi_handle=SimpleNamespace(dispose=lambda:events.append(('handle',index)))
        async def disconnect(self):
            assert all(not owner.callbacks.active for owner in owners)
            events.append(('disconnect',self.index))
            if self.index==failed_index:raise OSError('controlled owned-room failure')
    owners.extend(LiveKitOwner(Room(index))for index in range(2))
    native=NativeProcessOwner.__new__(NativeProcessOwner);native.pid=os.getpid();native.closed=False
    native.client=SimpleNamespace(_ffi_lib=SimpleNamespace(livekit_ffi_dispose=lambda:events.append('native')))
    namespace=dict(close_room_owners=close_room_owners,owners=owners,native=native,pixel_writer=None,
        publish_trace=SimpleNamespace(save_after_close=lambda _:events.append('trace')),
        cfg={'control_publish_trace_path':'unused','video_max_bitrate':8_000_000},
        time=SimpleNamespace(monotonic_ns=lambda:1000),
        channels={'status':object(),'telemetry':SimpleNamespace(put_nowait=terminal.append)},
        _offer_latest=lambda _,value:terminal.append(value),reject_counts={},counts={},
        codecs=[],video_counters=[],decode_timing={},unidentified_decodes=[],
        unidentified_decodes_overflow=0,operator_link=None,receiver_trace=NativeReceiverTrace(),receiver_video_stats=[])
    with pytest.raises(ExceptionGroup,match='room owner teardown incomplete'):
        asyncio.run(original_finalizer(namespace)())
    assert [value for value in events if value[0]=='disconnect']==[('disconnect',1),('disconnect',0)]
    assert ('handle',failed_index)not in events and ('handle',1-failed_index)in events
    assert 'native'not in events and 'trace'not in events and terminal==[]
    assert not native.closed
