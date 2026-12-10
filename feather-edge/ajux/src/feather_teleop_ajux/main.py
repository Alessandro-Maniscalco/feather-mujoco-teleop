"""Entry point for the Ajux LiveKit gateway."""

from __future__ import annotations

import asyncio
import logging
import signal
import sys
import json

from livekit import rtc

from feather_teleop_ajux.calibration import HandCalibration
from feather_teleop_ajux.config import load_config
from feather_teleop_ajux.control_receiver import ControlReceiver
from feather_teleop_ajux.gateway import create_gateway
from feather_teleop_ajux.session import fetch_robot_token
from feather_teleop_ajux.state_publisher import StatePublisher
from feather_teleop_ajux.video_source import VideoPublisher
from feather_teleop_ajux.operator_diagnostics import OperatorDiagnostics

logger = logging.getLogger(__name__)


async def run() -> None:
    config = load_config()
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        stream=sys.stdout,
    )

    logging.getLogger("httpx").setLevel(logging.WARNING)

    token, room_name = await fetch_robot_token(config)
    session_id = room_name  # Fixed room per robot acts as the session scope.

    gateway = create_gateway(config.gateway_mode, config.actuator_enabled,
                             mujoco_url=config.mujoco_url, session_id=session_id)
    calibration = HandCalibration()
    control_receiver = ControlReceiver(
        gateway=gateway,
        calibration=calibration,
        timeout_ms=config.control_timeout_ms,
        session_id=session_id,
    )

    room = rtc.Room()
    diagnostics = OperatorDiagnostics()
    clock_tasks=set()
    def clock_finished(task):
        clock_tasks.discard(task)
        if not task.cancelled():
            error=task.exception()
            if error:logger.warning('Clock response unavailable: %s',type(error).__name__)
    def clock_reply(response):
        sid=control_receiver._operator_sid
        async def send():
            if sid!=control_receiver._operator_sid:return
            await room.local_participant.publish_data(json.dumps(response,separators=(',',':')).encode(),
                                                       reliable=False,topic='robot.clock',destination_identities=['operator'])
        if len(clock_tasks)<4:
            task=asyncio.create_task(send());clock_tasks.add(task)
            task.add_done_callback(clock_finished)
    control_receiver.clock_reply=clock_reply

    @room.on("connected")
    def on_connected() -> None:
        logger.info("Connected to room %s as %s", room.name, room.local_participant.identity)

    @room.on("disconnected")
    def on_disconnected(*_args) -> None:
        logger.info("Disconnected from room")
        gateway.safe_stop()

    @room.on("participant_disconnected")
    def on_participant_disconnected(participant) -> None:
        if participant.identity == "operator":
            control_receiver.disconnect_operator(participant)

    @room.on("participant_connected")
    def on_participant_connected(participant) -> None:
        if participant.identity == "operator":
            control_receiver.bind_operator(participant)

    @room.on("data_received")
    def on_data(data_packet: rtc.DataPacket) -> None:
        if data_packet.topic == 'operator.diagnostics':
            diagnostics.accept(data_packet,control_receiver._operator_sid)
            return
        control_receiver.on_data_received(data_packet)

    @room.on("connection_quality_changed")
    def on_quality_changed(participant, quality) -> None:  # noqa: ANN001
        logger.info("Connection quality changed for %s: %s", participant, quality)

    logger.info("Connecting to LiveKit at %s", config.livekit_url)
    await room.connect(config.livekit_url, token,options=rtc.RoomOptions(dynacast=False))
    for participant in room.remote_participants.values():
        if participant.identity == "operator":
            control_receiver.bind_operator(participant)

    stop_event = asyncio.Event()

    state_publisher = StatePublisher(
        local_participant=room.local_participant,
        gateway=gateway,
        control_receiver=control_receiver,
        session_id=session_id,
        interval_s=1/60 if config.gateway_mode == "mujoco" else 0.1,
    )
    video_publisher = VideoPublisher(
        local_participant=room.local_participant,
        device=config.camera_device,
        width=config.camera_width,
        height=config.camera_height,
        fps=config.camera_fps,
        snapshot_url=gateway.http_url + "/snapshot.jpg" if config.gateway_mode == "mujoco" else None,
    )

    tasks = [
        asyncio.create_task(control_receiver.watchdog(stop_event)),
        asyncio.create_task(state_publisher.run(stop_event)),
        asyncio.create_task(video_publisher.run(stop_event)),
    ]
    if config.gateway_mode == "mujoco":
        tasks.append(asyncio.create_task(state_publisher.run_leases(stop_event)))

    def shutdown() -> None:
        logger.info("Shutdown signal received")
        stop_event.set()

    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, shutdown)

    await stop_event.wait()
    logger.info("Shutting down...")

    await asyncio.gather(*tasks, return_exceptions=True)
    for task in clock_tasks:task.cancel()
    await asyncio.gather(*clock_tasks,return_exceptions=True)
    gateway.safe_stop()
    await room.disconnect()
    if hasattr(gateway, "close"): gateway.close()
    control_receiver.trace.close()
    diagnostics.close()


def main() -> None:
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
