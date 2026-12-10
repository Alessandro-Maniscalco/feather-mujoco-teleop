"""Capture and publish the front_camera video track."""

from __future__ import annotations

import asyncio
import logging
import time
import base64
import json
import os
import math

import cv2
import httpx
import numpy as np
from livekit import rtc
from livekit.rtc._proto.video_frame_pb2 import FrameMetadata
from .camera_metadata import pack_camera
from .shared_frame import FrameReader
from .timing import TimingTrace

logger = logging.getLogger(__name__)

def codec_details(rows):
    """Internal codec IDs are lookup keys only; retain fixed public media fields."""
    codecs={}
    for row in rows:
        if not row.HasField('codec'):continue
        record=row.codec
        mime=record.codec.mime_type
        if mime not in ('video/H264','video/H265','video/VP8','video/VP9','video/AV1'):continue
        fields={'codec_mime_type':mime}
        for part in record.codec.sdp_fmtp_line.split(';'):
            key,separator,value=part.strip().partition('=')
            if not separator:continue
            if key=='profile-level-id' and len(value)==6 and all(c in '0123456789abcdefABCDEF' for c in value):
                fields['h264_profile_level_id']=value.lower()
            elif key=='packetization-mode' and value in ('0','1','2'):fields['h264_packetization_mode']=int(value)
            elif key=='level-asymmetry-allowed' and value in ('0','1'):fields['h264_level_asymmetry_allowed']=int(value)
        codecs[record.rtc.id]=fields
    return codecs

def encoder_counters(rows):
    """Bounded media-only counters, never copy the full transport statistics."""
    output=[];codecs=codec_details(rows)
    for row in rows:
        if len(output)>=8:break
        if not row.HasField('outbound_rtp') or row.outbound_rtp.stream.kind!='video':continue
        stats=row.outbound_rtp.outbound
        stream=row.outbound_rtp.stream
        values={'ssrc':stream.ssrc if stream.HasField('ssrc') else -1}
        values.update(codecs.get(stream.codec_id,{'codec_mime_type':'unknown'}))
        for key in ('frames_encoded','total_encode_time','frame_width','frame_height','target_bitrate',
                    'quality_limitation_resolution_changes','total_packet_send_delay','frames_sent'):
            value=getattr(stats,key) if stats.HasField(key) else -1
            values[key]=value if math.isfinite(value) and value>=0 else -1
        values['encoder_implementation']=stats.encoder_implementation[:64] if stats.HasField('encoder_implementation') else 'unknown'
        output.append(values)
    return output


class VideoPublisher:
    """Publishes a local camera as the front_camera track."""

    def __init__(
        self,
        local_participant: rtc.LocalParticipant,
        device: int,
        width: int,
        height: int,
        fps: float,
        snapshot_url: str | None = None,
    ) -> None:
        self._participant = local_participant
        self._device = device
        self._width = width
        self._height = height
        self._fps = fps
        self._snapshot_url = snapshot_url
        # Simulation-only, one old packet at the following frame. Original
        # identity/time are retained; this cannot renew a lease or old pixels.
        self._repeat_metadata = bool(snapshot_url) and os.environ.get('QUEST_CAMERA_METADATA_REPEAT','1') == '1'
        self._embedded = bool(snapshot_url) and os.environ.get('QUEST_EMBED_CAMERA','0') == '1'
        self._legacy_metadata = os.environ.get('QUEST_CAMERA_LEGACY_METADATA','1') != '0'
        if snapshot_url and not self._legacy_metadata and not self._embedded:
            raise ValueError('Frame-associated metadata required before disabling compatibility packets')
        path = os.environ.get('QUEST_SHARED_FRAME') if snapshot_url else None
        self._shared = FrameReader(path) if path else None
        self._trace = TimingTrace('video')
        self._stats_task = None
        self._legacy_task = None
        self._legacy_queue = asyncio.Queue(maxsize=1)

    def offer_legacy(self,camera,payload,previous=None):
        # Read-only compatibility never waits on the camera's critical path.
        # One pending frame supersedes older unsent data; IDs/times stay exact.
        current=(payload,camera['frame_id'],camera['capture_time_s'])
        item=(current,) if previous is None else (current,previous)
        if self._legacy_queue.full():
            self._legacy_queue.get_nowait()
            self._trace.record('legacy_metadata_superseded',camera['frame_id'])
        self._legacy_queue.put_nowait(item)

    async def publish_legacy(self,stop_event):
        while not stop_event.is_set():
            payloads=await self._legacy_queue.get()
            for payload,identity,captured in payloads:
                if stop_event.is_set():return
                if time.monotonic()-captured>.25:
                    self._trace.record('legacy_metadata_stale',identity);break
                started=time.monotonic()
                try:
                    await asyncio.wait_for(self._participant.publish_data(payload,reliable=False,topic='robot.camera'),2.)
                    self._trace.record('legacy_metadata_sent',identity,publish_ms=(time.monotonic()-started)*1000)
                except Exception as exc:
                    self._trace.record('legacy_metadata_unavailable',identity,reason=type(exc).__name__)
                    break

    async def observe_encoder(self,track,stop_event,interval=5.,timeout=3.):
        await asyncio.sleep(min(2.,interval))
        while not stop_event.is_set():
            started=time.monotonic()
            try:rows=await asyncio.wait_for(track.get_stats(),timeout)
            except Exception as exc:
                self._trace.record('encoder_stats_unavailable',reason=type(exc).__name__)
                return  # No repeated requests while a native query may be stalled.
            if stop_event.is_set():return
            for counters in encoder_counters(rows):
                self._trace.record('encoder_stats',query_ms=(time.monotonic()-started)*1000,**counters)
            try:await asyncio.wait_for(stop_event.wait(),interval)
            except asyncio.TimeoutError:pass

    async def simulation_frame(self, client, last_capture):
        if self._shared:
            try:
                camera, pixels = await asyncio.to_thread(self._shared.read, last_capture)
                if camera is None:
                    return None, None
                return camera, np.frombuffer(pixels, np.uint8).reshape(camera['height'], camera['width'], 3)
            except FileNotFoundError:
                return None, None
        params={} if last_capture is None else dict(after=last_capture[0],after_time=last_capture[1])
        response=await client.get(self._snapshot_url.replace('/snapshot.jpg','/frame.rgb'),params=params)
        if response.status_code==204:return None,None
        if response.status_code==404:
            # Compatibility with an older simulator. Hardware capture is a
            # separate branch and does not use either HTTP route.
            response=await client.get(self._snapshot_url.replace('/snapshot.jpg','/frame'))
            response.raise_for_status();captured=response.json();camera=captured['camera']
            if (camera['frame_id'],camera['capture_time_s'])==last_capture:return None,None
            bgr=cv2.imdecode(np.frombuffer(base64.b64decode(captured['jpeg_base64']),dtype=np.uint8),cv2.IMREAD_COLOR)
            if bgr is None:raise ValueError('Invalid simulation JPEG')
            return camera,cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        response.raise_for_status()
        encoded=response.headers.get('x-simulation-camera','')
        if not encoded or len(encoded)>8192:raise ValueError('Missing or oversized frame metadata')
        camera=json.loads(base64.b64decode(encoded,validate=True))
        width,height=int(camera['width']),int(camera['height'])
        if not (0<width<=4096 and 0<height<=4096) or len(response.content)!=width*height*3:
            raise ValueError('Simulation RGB dimensions do not match pixels')
        return camera,np.frombuffer(response.content,dtype=np.uint8).reshape(height,width,3)

    async def run(self, stop_event: asyncio.Event) -> None:
        try:
            await self._run(stop_event)
        finally:
            if self._legacy_task:
                self._legacy_task.cancel()
                await asyncio.gather(self._legacy_task,return_exceptions=True)
            if self._stats_task:
                self._stats_task.cancel()
                await asyncio.gather(self._stats_task,return_exceptions=True)
            if getattr(self,'_cap',None) is not None:self._cap.release()
            if getattr(self,'_client',None) is not None:await self._client.aclose()
            if self._shared:self._shared.close()
            self._trace.close()

    async def _run(self, stop_event: asyncio.Event) -> None:
        cap = None if self._snapshot_url else cv2.VideoCapture(self._device)
        client = httpx.AsyncClient(timeout=.5) if self._snapshot_url else None
        self._cap,self._client=cap,client
        if cap is not None:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            cap.set(cv2.CAP_PROP_FPS, self._fps)

        if cap is not None and not cap.isOpened():
            logger.error("Failed to open camera device %s", self._device)
            return

        source = rtc.VideoSource(self._width, self._height)
        track = rtc.LocalVideoTrack.create_video_track("front_camera", source)

        options = rtc.TrackPublishOptions(
            source=rtc.TrackSource.SOURCE_CAMERA,
            video_encoding=rtc.VideoEncoding(
                max_framerate=self._fps,
                max_bitrate=int(os.environ.get('QUEST_VIDEO_BITRATE','8000000')) if self._snapshot_url else 2_000_000,
            ),
        )
        if self._snapshot_url:
            options.simulcast=False
            options.frame_metadata_features.append(1)  # negotiated frame ID
            if self._embedded:
                options.frame_metadata_features.extend([0, 2])  # capture timestamp and compact pose
            codec = os.environ.get('QUEST_VIDEO_CODEC')
            if codec:
                options.video_codec = getattr(rtc.VideoCodec, codec.upper())
            encoder = os.environ.get('QUEST_VIDEO_ENCODER')
            if encoder:
                from livekit.rtc._proto.room_pb2 import VideoEncoderBackend,DegradationPreference
                options.video_encoder = VideoEncoderBackend.Value('ENCODER_BACKEND_' + encoder.upper())
                options.degradation_preference = DegradationPreference.Value('DEGRADATION_PREFERENCE_MAINTAIN_FRAMERATE')
        await self._participant.publish_track(track, options)
        logger.info("Published front_camera track")
        if client and self._trace.thread is not None and callable(getattr(track,'get_stats',None)):
            self._stats_task=asyncio.create_task(self.observe_encoder(track,stop_event))

        if client and self._legacy_metadata:
            self._legacy_task=asyncio.create_task(self.publish_legacy(stop_event))

        interval = 1.0 / self._fps
        started_at = time.perf_counter_ns()
        frame_count = 0
        last_capture = None
        previous_metadata = None
        previous_capture_time = None
        last_log = time.perf_counter()
        next_frame_at = last_log

        while not stop_event.is_set():
            loop_start = time.perf_counter()
            if client:
                try:
                    camera, pixels = await self.simulation_frame(client,last_capture)
                    if camera is None:
                        # A periodic full-frame sleep aliases against capture
                        # phase and misses frames. Poll only the tiny shared
                        # header/metadata until the next immutable frame exists.
                        await asyncio.sleep(min(.002,interval))
                        continue
                    capture=(camera['frame_id'],camera['capture_time_s'])
                    if capture==last_capture:
                        await asyncio.sleep(max(0,interval-(time.perf_counter()-loop_start)))
                        continue
                    ok = pixels is not None
                except (httpx.HTTPError,ValueError,KeyError,TypeError):
                    ok, pixels = False, None
            else:
                ok, pixels = await asyncio.to_thread(cap.read)
            if not ok or pixels is None:
                logger.warning("Camera read failed")
                await asyncio.sleep(0.05)
                continue

            read_finished = time.monotonic()
            if client and read_finished-camera['capture_time_s'] > .25:
                self._trace.record('drop_raw',camera['frame_id'],reason='source_age',age_s=read_finished-camera['capture_time_s'])
                await asyncio.sleep(interval)
                continue

            if pixels.shape[1] != self._width or pixels.shape[0] != self._height:
                pixels = cv2.resize(pixels, (self._width, self._height), interpolation=cv2.INTER_AREA)
                if client:
                    camera = dict(camera)
                    if camera.get('intrinsics'):
                        camera['intrinsics'] = dict(camera['intrinsics'])
                        for key in ('fx','cx'):
                            camera['intrinsics'][key] *= self._width/camera['width']
                        for key in ('fy','cy'):
                            camera['intrinsics'][key] *= self._height/camera['height']
                    camera['width'],camera['height']=self._width,self._height

            # HTTP pixels are already RGB. Keep the tested SDK RGBA format,
            # while avoiding JPEG decode and an intermediate BGR conversion.
            use_i420=client and os.environ.get('QUEST_VIDEO_I420','0')=='1'
            rgba = cv2.cvtColor(pixels,cv2.COLOR_RGB2YUV_I420 if use_i420 else cv2.COLOR_RGB2RGBA if client else cv2.COLOR_BGR2RGBA)
            rgba = np.ascontiguousarray(rgba)
            frame = rtc.VideoFrame(
                self._width,
                self._height,
                rtc.VideoBufferType.I420 if use_i420 else rtc.VideoBufferType.RGBA,
                # A flat contiguous view is accepted by the installed SDK.
                # Keep this freshly allocated array owned by VideoFrame through
                # synchronous capture; never mutate/reuse an in-flight buffer.
                memoryview(rgba.reshape(-1)),
            )
            timestamp_us = (time.perf_counter_ns() - started_at) // 1_000
            if client:
                payload=json.dumps(camera,separators=(',',':')).encode() if self._legacy_metadata else None
                metadata=FrameMetadata(frame_id=camera['frame_id'])
                if self._embedded:
                    metadata.user_timestamp=int(camera['capture_time_s']*1e6)
                    metadata.user_data=pack_camera(camera)
                before_capture=time.monotonic()
                source.capture_frame(frame,timestamp_us=timestamp_us,metadata=metadata)
                self._trace.record('submit',camera['frame_id'],capture_s=camera['capture_time_s'],
                                   read_s=read_finished,encode_submit_s=before_capture,
                                   capture_call_ms=(time.monotonic()-before_capture)*1000,
                                   readback_s=camera.get('readback_time_s'),shared=self._shared is not None)
                last_capture=capture
                # A resumed capture must not resurrect metadata from before a
                # video interruption. Only adjacent, timely captures repeat.
                gap = None if previous_capture_time is None else camera['capture_time_s']-previous_capture_time
                if payload is not None:
                    repeat=previous_metadata if self._repeat_metadata and previous_metadata is not None and 0 < gap <= 2*interval else None
                    self.offer_legacy(camera,payload,repeat)
                previous_metadata=(payload,camera['frame_id'],camera['capture_time_s']) if payload is not None else None
                previous_capture_time=camera['capture_time_s']
            else:source.capture_frame(frame, timestamp_us=timestamp_us)

            frame_count += 1
            now = time.perf_counter()
            if now - last_log >= 2.0:
                logger.info("Published %s frames in %.1fs", frame_count, now - last_log)
                frame_count = 0
                last_log = now

            next_frame_at += interval
            if next_frame_at < time.perf_counter()-interval:
                next_frame_at=time.perf_counter()
            sleep_for = next_frame_at-time.perf_counter()
            if sleep_for > 0:
                await asyncio.sleep(sleep_for)
