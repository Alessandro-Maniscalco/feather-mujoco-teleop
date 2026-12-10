"""Bounded actual preview decode measurement on the robot host, not Quest."""
import argparse
import asyncio
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from livekit import api,rtc
from feather_teleop_ajux.camera_metadata import unpack_camera
from feather_teleop_ajux.generated.state_pb2 import StateMessage


async def run(config,output,seconds):
    room=rtc.Room();rows=[];states=[];tasks=set();ready=asyncio.Event()
    async def decode(track):
        stream=rtc.VideoStream(track,capacity=1,format=rtc.VideoBufferType.RGBA)
        try:
            async for event in stream:
                metadata=event.metadata
                if metadata is None or not metadata.frame_id or not metadata.user_data:
                    rows.append(dict(metadata_missing=True));continue
                camera=unpack_camera(metadata.user_data,metadata.frame_id)
                rows.append(dict(frame_id=camera['frame_id'],source_s=camera['capture_time_s'],
                                 decoded_s=time.monotonic(),width=event.frame.width,height=event.frame.height,
                                 stereo_layout=camera.get('stereo_layout','mono'),eye_width=camera['width'],eye_height=camera['height'],
                                 intrinsics=camera.get('intrinsics'),right_intrinsics=camera.get('right_intrinsics'),
                                 stereo_baseline_m=camera.get('stereo_baseline_m')))
                if camera.get('stereo_layout')=='side_by_side':
                    assert event.frame.width%2==0
                    assert abs(event.frame.width/event.frame.height-2*camera['width']/camera['height'])<=2/event.frame.height
                ready.set()
        finally:
            await stream.aclose()
    @room.on('track_subscribed')
    def subscribed(track,publication,participant):
        if participant.identity=='ajux-carm-preview' and isinstance(track,rtc.RemoteVideoTrack):
            task=asyncio.create_task(decode(track));tasks.add(task)
    @room.on('data_received')
    def received(packet):
        if packet.participant and packet.participant.identity=='ajux-carm-preview' and packet.topic=='robot.state':
            state=StateMessage.FromString(packet.data)
            assert not state.simulation_only and not state.control_active and not state.actuator_enabled
            status=json.loads(state.simulation_status_json)
            assert status['source_kind']=='physical_preview' and not status['control_eligible']
            states.append(dict(source_s=status['observation_time_s'],received_s=time.monotonic()))
    token=api.AccessToken(config['LIVEKIT_API_KEY'],config['LIVEKIT_API_SECRET']).with_identity('camera-qualification-observer')
    token.with_grants(api.VideoGrants(room_join=True,room='feather-carm-physical-preview',
                                    can_publish=False,can_subscribe=True,can_publish_data=False))
    try:
        await room.connect(config['LIVEKIT_URL'],token.to_jwt())
        try:
            await asyncio.wait_for(ready.wait(),20)
        except asyncio.TimeoutError:
            for task in tasks:
                if task.done():task.result()
            raise RuntimeError('No paired frame: decoded='+str(len(rows))+' states='+str(len(states)))
        await asyncio.sleep(5)
        rows.clear();states.clear()
        await asyncio.sleep(seconds)
        for task in tasks:
            if task.done():task.result()
    finally:
        for task in tasks:task.cancel()
        await asyncio.gather(*tasks,return_exceptions=True)
        await room.disconnect()
    paired=[r for r in rows if not r.get('metadata_missing')]
    if len(paired)<seconds*10 or not states:raise RuntimeError('Insufficient paired preview/video state')
    ages=[(r['decoded_s']-r['source_s'])*1000 for r in paired]
    gaps=np.diff([r['decoded_s'] for r in paired])*1000
    report=dict(scope='Actual ZED readout to same robot-host LiveKit Cloud receiver decode; excludes Quest, compositor, exposure centre and scanout',
                samples=len(paired),metadata_missing=sum(r.get('metadata_missing',False) for r in rows),
                image_to_decode_ms=dict(zip(('p50','p95','p99'),np.percentile(ages,[50,95,99]).tolist())),
                decoded_gap_ms=dict(zip(('p50','p95','p99'),np.percentile(gaps,[50,95,99]).tolist())),
                maximum_gap_ms=float(max(gaps)),state_samples=len(states),
                state_delivery_ms=dict(zip(('p50','p95','p99'),np.percentile([(r['received_s']-r['source_s'])*1000 for r in states],[50,95,99]).tolist())),
                raster=[paired[-1]['width'],paired[-1]['height']],
                eye_raster=[paired[-1]['eye_width'],paired[-1]['eye_height']],
                stereo_layout=paired[-1]['stereo_layout'],intrinsics=paired[-1]['intrinsics'],
                right_intrinsics=paired[-1]['right_intrinsics'],stereo_baseline_m=paired[-1]['stereo_baseline_m'],
                capture_clock_bracket_separately_recorded=True,hardware_commands_sent=False)
    output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--seconds',type=float,default=15)
    a=p.parse_args()
    if not 5<=a.seconds<=30:p.error('Bounded 5-30 seconds only')
    asyncio.run(run(json.loads(a.config.read_text()),a.output,a.seconds))
