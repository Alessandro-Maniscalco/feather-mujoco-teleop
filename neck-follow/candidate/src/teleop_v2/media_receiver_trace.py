"""Bounded passive native video witnesses. No retries, authority or new tasks."""
import asyncio
from copy import deepcopy
import math
from pathlib import Path
import time
import traceback


def exception_witness(error):
    # Arbitrary SDK messages can contain endpoint/room/credential strings.
    return dict(type=type(error).__name__[:96], module=type(error).__module__[:96],
        origin=[dict(file=Path(f.filename).name[:96], line=f.lineno, function=f.name[:96])
                for f in traceback.extract_tb(error.__traceback__, limit=4)])


class NativeReceiverTrace:
    def __init__(self):
        self.subscriptions=0;self.streams=[]

    def subscribe(self):
        self.subscriptions+=1
        if len(self.streams)>=4:return None
        self.streams.append(dict(index=self.subscriptions, subscribed_ns=time.monotonic_ns(),
            received_events=0, accepted_events=0, last_received=None, last_accepted=None, tasks={}))
        return len(self.streams)-1

    def received(self,index,event):
        if index is None:return
        metadata=event.metadata;raw=None if metadata is None else metadata.user_data
        value=dict(received_ns=time.monotonic_ns(), frame_id=None if metadata is None else metadata.frame_id,
            original_ns=int.from_bytes(raw,'big') if isinstance(raw,bytes) and len(raw)==8 else None,
            timestamp_us=event.timestamp_us,width=event.frame.width,height=event.frame.height)
        state=self.streams[index];state['received_events']+=1;state['last_received']=value

    def accepted(self,index,capture,decoded_ns):
        if index is None:return
        ref=capture.reference
        state=self.streams[index];state['accepted_events']+=1
        state['last_accepted']=dict(reference=dict(epoch=ref.epoch,frame_id=ref.frame_id,profile_hash=ref.profile_hash),
            original_ns=capture.source.original_ns,decoded_ns=decoded_ns)

    def watch(self,index,kind,task,retiring):
        if index is None:return
        if kind not in ('consumer','sdk_stream'):raise ValueError('explicit_video_task_kind')
        state=self.streams[index]['tasks'];state[kind]=dict(done=False,cancelled=False)
        def finished(completed):
            row=dict(done=True,cancelled=completed.cancelled(),observed_ns=time.monotonic_ns(),retiring=bool(retiring()))
            if not completed.cancelled():
                error=completed.exception()
                row['exception']=None if error is None else exception_witness(error)
            state[kind]=row
        task.add_done_callback(finished)

    def snapshot(self):
        return dict(schema='native-video-receiver-witness-v1',subscriptions=self.subscriptions,
            omitted_streams=max(0,self.subscriptions-len(self.streams)),streams=deepcopy(self.streams))


async def receiver_stats(track,timeout_s=.25):
    """One terminal-only supported SDK request; whitelist media fields only."""
    started=time.monotonic_ns()
    try:
        stats=await asyncio.wait_for(track.get_stats(),timeout_s)
        rows=[]
        for row in stats:
            if len(rows)>=4:break
            if not row.HasField('inbound_rtp') or row.inbound_rtp.stream.kind!='video':continue
            inbound=row.inbound_rtp;values={}
            for group,names in ((inbound.received,('packets_received','packets_lost','jitter')),
                    (inbound.inbound,('frames_received','frames_decoded','key_frames_decoded','frames_dropped',
                        'bytes_received','nack_count','pli_count','fir_count','total_decode_time',
                        'jitter_buffer_delay','jitter_buffer_emitted_count'))):
                for name in names:
                    if group.HasField(name):
                        value=getattr(group,name)
                        if type(value) in (int,float) and math.isfinite(value):values[name]=value
            rows.append(values)
        return dict(started_ns=started,finished_ns=time.monotonic_ns(),status='ok',rows=rows)
    except Exception as error:
        return dict(started_ns=started,finished_ns=time.monotonic_ns(),status='error',exception=exception_witness(error))
