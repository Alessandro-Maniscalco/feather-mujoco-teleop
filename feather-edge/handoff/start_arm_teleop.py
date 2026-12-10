"""Second stage, called inside the same reviewed sole SDK owner.

Requires the live completed JointCheck, approved runtime, source and camera.
Does not initialize/enable/home/disable hardware or load secrets from source.
"""
import argparse
import asyncio
import sys
from pathlib import Path

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'ajux/src'))
from feather_teleop_ajux.physical_service import serve
from feather_teleop_ajux.sdk020_runtime import QUALIFICATIONS


async def start_teleop(completed_check, runtime, connection, stop, *, site_id,
                       tool_sha256, registered_camera_producer,
                       registration_observer, **service_options):
    """No editable pass-file or simulated trial can authorize real targets.

    First validate identity/readiness and camera callbacks, then transfer only
    the application command lane. The SDK remains the same gravity/motor owner.
    The site supplies the actual registered producer, not a guessed mount.
    """
    if not getattr(runtime,'execution_requested',False):
        raise ValueError('Explicit qualified physical runtime required')
    if not isinstance(stop,asyncio.Event) or stop.is_set():
        raise ValueError('Fresh explicit service Stop event required')
    if not callable(registered_camera_producer) or not callable(registration_observer):
        raise ValueError('Actual registered camera producer/observer required')
    capabilities=runtime._capabilities()
    if any(capabilities.get(key) is not True for key in QUALIFICATIONS):
        raise ValueError('Teleop owner/calibration/camera qualification incomplete')
    if runtime.registration_source is None:
        raise ValueError('Actual per-image measured registration required')
    completed_check.require_pass(runtime,site_id=site_id,tool_sha256=tool_sha256)
    # Stop further test commands before connecting. Keep the shared bridge live.
    completed_check.freeze_event.set()
    completed_check.status='teleop_handoff'
    loop=asyncio.get_running_loop()
    def stop_from_display(reason):
        # HTTP runs on another thread. Latch logical Stop before any new pose,
        # then wake the asyncio service using its own event-loop thread.
        try:runtime.stop('operator_stop')
        finally:loop.call_soon_threadsafe(stop.set)
    completed_check.external_freeze=stop_from_display
    completed_check._log('teleop_handoff',runtime_epoch=runtime.runtime_epoch)
    try:
        return await serve(connection,runtime,stop,
                           registered_camera_producer=registered_camera_producer,
                           registration_publisher=runtime.registration_source,
                           registration_observer=registration_observer,
                           **service_options)
    finally:
        with completed_check.lock:
            completed_check.external_freeze=None
            completed_check.completed=False
            if completed_check.status=='teleop_handoff':completed_check.status='teleop_finished'
            completed_check._log('teleop_service_end')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    parser.error('Call start_teleop inside the accepted owner after its measured joint trial; no hardware factory or auto-enable')
