"""Opt-in passive received-video recording, never robot control/camera capture.

Separate recorder identity and subscribe-only grants preserve the Quest owner.
One bounded writer saves VFR video with receipt-time PTS and frame-ID sidecars.
"""
import argparse
import asyncio
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
import uuid
from datetime import timedelta
from fractions import Fraction


class VideoRecorder:
    def __init__(self, directory, *, source, capacity=8):
        if type(capacity) is not int or not 1<=capacity<=32:raise ValueError('Bounded recording queue required')
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=False,mode=0o700)
        self.source={k:v for k,v in source.items() if k in ('kind','room','publisher','track','recorder_identity')}
        self.queue=queue.Queue(maxsize=capacity)
        self.stop=threading.Event();self.error=None;self.dropped=0;self.written=0
        self.parts=[];self.thread=threading.Thread(target=self._write,daemon=True);self.thread.start()

    def offer(self, pixels, width, height, received_s, frame_id, capture_s=None):
        if type(width) is not int or type(height) is not int or width<2 or height<2 or width%2 or height%2 or width*height>16_777_216:
            raise ValueError('Bounded even RGB raster required')
        if len(pixels)!=width*height*3 or not math.isfinite(received_s) or received_s<0:
            raise ValueError('Complete RGB frame and monotonic receipt required')
        if capture_s is not None and (not math.isfinite(capture_s) or capture_s<0):raise ValueError('Invalid capture time')
        if type(frame_id) is not int or frame_id<0:raise ValueError('Invalid frame ID')
        if self.error is not None or self.stop.is_set():return False
        try:self.queue.put_nowait((bytes(pixels),width,height,received_s,frame_id,capture_s));return True
        except queue.Full:self.dropped+=1;return False

    def _write(self):
        container=None;sidecar=None;stream=None;shape=None;origin=None;last=-1;part=-1;previous_receipt=-1
        try:
            import av
            import numpy as np
            while not self.stop.is_set() or not self.queue.empty():
                try:pixels,width,height,received,identity,capture=self.queue.get(timeout=.1)
                except queue.Empty:continue
                if received<previous_receipt:raise ValueError('Recording receipt time regressed')
                previous_receipt=received
                if shape!=(width,height):
                    if container is not None:
                        for packet in stream.encode():container.mux(packet)
                        container.close();container=None;sidecar.close();sidecar=None
                    part+=1;shape=(width,height);origin=received;last=-1
                    if part>=64:raise ValueError('Too many recording raster changes')
                    path=self.directory/f'camera-{part:03d}.mp4';path.touch(mode=0o600,exist_ok=False)
                    container=av.open(str(path),'w');stream=container.add_stream('libx264',rate=30)
                    stream.width=width;stream.height=height;stream.pix_fmt='yuv420p';stream.time_base=Fraction(1,90000)
                    stream.codec_context.time_base=Fraction(1,90000)
                    stream.options={'crf':'20','preset':'veryfast','tune':'zerolatency'}
                    stream.codec_context.thread_count=1;stream.codec_context.max_b_frames=0
                    sidecar=(self.directory/f'camera-{part:03d}.frames.jsonl').open('x');os.chmod(sidecar.name,0o600)
                    self.parts.append(dict(video=path.name,frames=Path(sidecar.name).name,width=width,height=height,first_received_s=origin))
                pts=max(last+1,round((received-origin)*90000));last=pts
                frame=av.VideoFrame.from_ndarray(np.frombuffer(pixels,np.uint8).reshape(height,width,3),format='rgb24')
                frame.pts=pts;frame.time_base=Fraction(1,90000)
                for packet in stream.encode(frame):container.mux(packet)
                sidecar.write(json.dumps(dict(frame_id=identity,received_monotonic_s=received,
                    capture_source_s=capture,pts=pts,time_base='1/90000'))+'\n');self.written+=1
            if container is not None:
                for packet in stream.encode():container.mux(packet)
                container.close();container=None
        except Exception as error:self.error=type(error).__name__
        finally:
            if container is not None:
                try:container.close()
                except Exception:pass
            if sidecar is not None:sidecar.close()

    def close(self, *, session_error=None):
        self.stop.set();self.thread.join(10)
        if self.thread.is_alive():self.error='WriterTimeout'
        result=dict(source=self.source,recording_kind='received_camera_not_headset_mirror',
            codec='H264',encoder='libx264',variable_frame_rate=True,parts=self.parts,
            written_frames=self.written,dropped_recording_frames=self.dropped,error=self.error,
            session_error=session_error,
            successful=self.error is None and session_error is None and self.written>0,hardware_commands_sent=False,
            timing_note='PTS follows local receipt gaps; source capture times are a separate clock, not display scanout')
        path=self.directory/'recording.json';path.write_text(json.dumps(result,indent=2)+'\n');path.chmod(0o600)
        return result


def subscriber_grant(config, room_name, seconds):
    from livekit import api
    url=config['LIVEKIT_URL']
    if not isinstance(url,str) or not (url.startswith('wss://') or url in ('ws://127.0.0.1:7880','ws://localhost:7880')):
        raise ValueError('TLS endpoint or isolated loopback required')
    if any(not isinstance(config.get(key),str) or not config[key] for key in ('LIVEKIT_API_KEY','LIVEKIT_API_SECRET')):
        raise ValueError('Private LiveKit credentials required')
    identity='recorder-'+uuid.uuid4().hex
    token=api.AccessToken(config['LIVEKIT_API_KEY'],config['LIVEKIT_API_SECRET']).with_identity(identity).with_ttl(timedelta(seconds=seconds+60))
    token.with_grants(api.VideoGrants(room_join=True,room=room_name,can_publish=False,
                                    can_subscribe=True,can_publish_data=False))
    return url,token.to_jwt(),identity


async def record(config, directory, *, room_name, publisher, seconds=60, track_name='front_camera'):
    from livekit import rtc
    from .camera_metadata import unpack_camera
    if type(seconds) is not int or not 1<=seconds<=1800:raise ValueError('Recording duration must be 1..1800 seconds')
    url,token,identity=subscriber_grant(config,room_name,seconds)
    output=VideoRecorder(directory,source=dict(room=room_name,publisher=publisher,track=track_name,recorder_identity=identity))
    room=rtc.Room();tasks=set();selected=set()
    async def consume(track):
        stream=rtc.VideoStream(track,capacity=2,format=rtc.VideoBufferType.RGB24)
        try:
            async for event in stream:
                now=time.monotonic();metadata=event.metadata
                frame_id=int(metadata.frame_id) if metadata is not None else 0;capture=None
                if metadata is not None:
                    try:capture=unpack_camera(metadata.user_data,frame_id)['capture_time_s']
                    except (ValueError,KeyError,TypeError):pass
                output.offer(event.frame.data,event.frame.width,event.frame.height,now,frame_id,capture)
        finally:await stream.aclose()
    @room.on('track_subscribed')
    def subscribed(track,publication,participant):
        if participant.identity==publisher and track.kind==rtc.TrackKind.KIND_VIDEO and publication.name==track_name and not selected:
            selected.add(publication.sid);tasks.add(asyncio.create_task(consume(track)))
    result=None;session_error=None
    try:
        await asyncio.wait_for(room.connect(url,token),15)
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            for task in tasks:
                if task.done():
                    task.result();raise RuntimeError('Recording video lane ended')
            if output.error:raise RuntimeError('Recording writer failed: '+output.error)
            await asyncio.sleep(.1)
    except BaseException as error:
        session_error=type(error).__name__;raise
    finally:
        for task in tasks:task.cancel()
        await asyncio.gather(*tasks,return_exceptions=True)
        try:await asyncio.wait_for(room.disconnect(),5)
        except BaseException as error:
            session_error=session_error or type(error).__name__;raise
        finally:result=await asyncio.to_thread(output.close,session_error=session_error)
    if not result['successful']:raise RuntimeError('No playable recording; inspect recording.json')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--credentials',type=Path,required=True,help='Private LIVEKIT_URL/API_KEY/API_SECRET JSON; never an operator login')
    parser.add_argument('--room',required=True);parser.add_argument('--publisher',required=True)
    parser.add_argument('--seconds',type=int,default=60);parser.add_argument('--output',type=Path)
    args=parser.parse_args();directory=args.output or Path('recordings')/time.strftime('%Y%m%dT%H%M%SZ',time.gmtime())
    result=asyncio.run(record(json.loads(args.credentials.read_text()),directory,
        room_name=args.room,publisher=args.publisher,seconds=args.seconds))
    print(json.dumps(dict(output=str(directory.resolve()),frames=result['written_frames'],dropped=result['dropped_recording_frames'])))


if __name__=='__main__':main()
