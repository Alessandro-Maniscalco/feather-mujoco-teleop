"""Authenticated physical camera preview. No robot SDK, actuator or control path.

The separate preview room cannot initialize or command the robot. Publishing
measured robot state and admitting motion require the independent SDK owner
qualification. Stereo uses one synchronized side-by-side encoded frame;
camera intrinsics describe each eye independently.
"""
import argparse
import asyncio
import json
import signal
import time
from pathlib import Path
from livekit import api, rtc
from livekit.rtc._proto.video_frame_pb2 import FrameMetadata
from livekit.rtc._proto.room_pb2 import VideoEncoderBackend
from .camera_metadata import pack_camera
from .freshness import FreshnessContract
from .generated.state_pb2 import StateMessage
from .timing import TimingTrace
from .video_source import encoder_counters
from .zed_capture import ZedCapture, output_dimensions

ROOM = 'feather-carm-physical-preview'
IDENTITY = 'ajux-carm-preview'


def preview_status(now, camera_error=None, stereo=False):
    return dict(source_kind='physical_preview', control_eligible=False,
                measured_robot_feedback_qualified=False, physical_extrinsics_qualified=False,
                camera_model='ZED 2i', timestamp_semantics='sdk_image_start_readout',
                enabled=False, calibrated=False, grip_mode=False, stop_latched=False,
                protocol_version=2, motion_mode='preview', server_time_s=now,
                observation_time_s=now, view='robot', camera_control='preview',
                stereo_layout='side_by_side' if stereo else 'mono',
                reason=camera_error or 'Actual camera preview. Robot controls unavailable.')


def video_settings(config, stereo):
    bitrate = config.get('video_bitrate', 6_000_000 if stereo else 3_000_000)
    if type(bitrate) is not int or not 1_000_000 <= bitrate <= 8_000_000:
        raise ValueError('Preview bitrate must be an explicit bounded integer')
    backend = config.get('video_encoder', 'SOFTWARE')
    if backend not in ('SOFTWARE', 'AUTO', 'HARDWARE'):
        raise ValueError('Preview encoder must be SOFTWARE, AUTO or HARDWARE')
    width, height = output_dimensions(config.get('eye_width', 1280))
    return bitrate, backend, width, height


async def run(config, stop):
    trace = TimingTrace('physical-camera-preview', path=config['trace_dir'])
    stereo = config.get('stereo', False)
    if not isinstance(stereo, bool):
        raise ValueError('Stereo preview configuration must be explicitly boolean')
    bitrate, backend, eye_width, eye_height = video_settings(config, stereo)
    trace.record('video_configuration', stereo=stereo, bitrate_cap=bitrate, encoder_preference=backend,
                 eye_width=eye_width, eye_height=eye_height, publication_fps=30)
    camera = ZedCapture(serial=config['camera_serial'], settings_path=config['camera_settings'],
                        lock_path=Path(config['trace_dir'])/'camera.lock', fps=30, stereo=stereo, eye_width=eye_width)
    room = rtc.Room()
    tasks = set()
    contracts = {}

    async def clock_reply(request, identity):
        if identity != 'operator' or len(request) > 512:
            return
        try:
            decoded = json.loads(request)
            if not isinstance(decoded,dict):
                raise ValueError('Clock request must be an object')
            key = decoded.get('epoch')
            # Preview clocks carry no authority to a motor endpoint.
            if key not in contracts:
                contracts.clear()
                contracts[key] = FreshnessContract()
            reply = contracts[key].exchange(decoded)
            await asyncio.wait_for(room.local_participant.publish_data(
                json.dumps(reply,separators=(',',':')).encode(), reliable=False,
                destination_identities=[identity], topic='robot.clock'), 1.)
        except (ValueError, TypeError, asyncio.TimeoutError):
            trace.record('clock_rejected')

    async def publish_state():
        sequence = 0
        while not stop.is_set():
            now = time.monotonic()
            msg = StateMessage(session_id=ROOM, seq=sequence, timestamp_ns=time.time_ns(),
                               robot_connected=True, control_active=False, actuator_enabled=False,
                               simulation_only=False,
                               simulation_status_json=json.dumps(preview_status(now,camera.error,stereo),separators=(',',':')))
            sequence += 1
            await asyncio.wait_for(room.local_participant.publish_data(
                msg.SerializeToString(),reliable=False,topic='robot.state'),1.)
            await asyncio.sleep(.1)

    async def observe_encoder(track):
        while not stop.is_set():
            await asyncio.sleep(5)
            try:
                rows = await asyncio.wait_for(track.get_stats(),3.)
            except Exception as exc:
                trace.record('encoder_stats_unavailable',reason=type(exc).__name__)
                return  # Optional telemetry cannot interrupt the camera.
            for counters in encoder_counters(rows):
                trace.record('encoder_stats',**counters)

    @room.on('data_received')
    def received(packet):
        identity = packet.participant.identity if packet.participant else ''
        if packet.topic == 'robot.clock' and len(tasks) < 4:
            task = asyncio.create_task(clock_reply(packet.data, identity))
            tasks.add(task)
            task.add_done_callback(tasks.discard)
        elif packet.topic in ('robot.control', 'robot.action'):
            # Deliberately no actuator consumer, import or forwarding.
            trace.record('control_ignored', reason='camera_only')

    token = api.AccessToken(config['LIVEKIT_API_KEY'], config['LIVEKIT_API_SECRET']).with_identity(IDENTITY)
    token.with_grants(api.VideoGrants(room_join=True, room=ROOM, can_publish=True,
                                    can_subscribe=False, can_publish_data=True))
    try:
        await room.connect(config['LIVEKIT_URL'], token.to_jwt())
        source = rtc.VideoSource(eye_width*(2 if stereo else 1), eye_height)
        track = rtc.LocalVideoTrack.create_video_track('front_camera', source)
        options = rtc.TrackPublishOptions(source=rtc.TrackSource.SOURCE_CAMERA,
                    video_encoding=rtc.VideoEncoding(max_framerate=30, max_bitrate=bitrate),
                    video_codec=rtc.VideoCodec.H264, simulcast=False)
        # This is the independent LiveKit encoder, not ZED's SDK streaming
        # encoder. AUTO/HARDWARE are explicit experiments; stats must identify
        # the actual implementation, including any software fallback.
        options.video_encoder = VideoEncoderBackend.Value('ENCODER_BACKEND_'+backend)
        options.frame_metadata_features.extend([0, 1, 2])
        await room.local_participant.publish_track(track, options)
        camera.start()
        # Feedback and statistics do not block the image publication loop.
        state_task = asyncio.create_task(publish_state())
        background = {state_task,asyncio.create_task(observe_encoder(track))}
        last = 0
        submitted_origin = time.monotonic()
        while not stop.is_set():
            now = time.monotonic()
            if state_task.done():
                state_task.result()
                raise RuntimeError('Camera preview state lane stopped')
            if camera.error:
                raise RuntimeError(camera.error)
            sample = camera.latest(last)
            if sample is None:
                await asyncio.sleep(.002)
                continue
            last = sample.sequence
            if now-sample.readout_time_s+sample.clock_uncertainty_s > .25:
                trace.record('drop_source_age',last,age_s=now-sample.readout_time_s)
                continue
            frame = rtc.VideoFrame(sample.raster_width,sample.height,rtc.VideoBufferType.BGRA,sample.bgra)
            metadata = FrameMetadata(frame_id=last, user_timestamp=int(sample.readout_time_s*1e6),
                                     user_data=pack_camera(sample.wire_metadata()))
            before = time.monotonic()
            source.capture_frame(frame,timestamp_us=int((before-submitted_origin)*1e6),metadata=metadata)
            trace.record('submit',last,source_image_ns=sample.image_ns,readout_time_s=sample.readout_time_s,
                         clock_uncertainty_s=sample.clock_uncertainty_s,received_s=sample.received_s,
                         submit_s=before,call_ms=(time.monotonic()-before)*1000,
                         stereo=stereo,raster_width=sample.raster_width,eye_width=sample.width,
                         stereo_baseline_m=sample.stereo_baseline_m)
    finally:
        for task in locals().get('background',()):
            task.cancel()
        await asyncio.gather(*locals().get('background',()),return_exceptions=True)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks,return_exceptions=True)
        try:
            await asyncio.to_thread(camera.close)
        finally:
            await room.disconnect()
            trace.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,required=True)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    for key in ('LIVEKIT_URL','LIVEKIT_API_KEY','LIVEKIT_API_SECRET','camera_serial','camera_settings','trace_dir'):
        if key not in config:
            parser.error('Missing camera preview configuration: '+key)
    async def entry():
        stop = asyncio.Event()
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGINT,signal.SIGTERM):
            loop.add_signal_handler(sig,stop.set)
        await run(config,stop)
    asyncio.run(entry())


if __name__ == '__main__':
    main()
