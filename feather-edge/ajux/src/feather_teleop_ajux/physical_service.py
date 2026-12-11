"""Supervised physical-room service for an externally approved SDK owner.

This module never creates a FeatherRobot, owner factory, camera or credentials.
The caller injects the already-qualified runtime and camera coroutine. Calling
serve explicitly connects LiveKit; construction/import performs no I/O. There
is no automatic enable, reconnection, owner takeover or fallback to preview.
"""
from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
import inspect
import json
import os
from pathlib import Path
import stat
from typing import Callable

from .physical_transport import PhysicalRoomBinding, ROOM
from .runtime_diagnostics import RuntimeDiagnostics


@dataclass(frozen=True)
class ServiceConnection:
    url: str
    token: str = field(repr=False)
    room_name: str = ROOM
    connect_timeout_s: float = 10.
    cleanup_timeout_s: float = 2.
    health_interval_s: float = .05

    @classmethod
    def from_invite(cls, path):
        """Load one operator-issued robot token inside the approved owner."""
        with Path(path).open() as invite:
            mode = os.fstat(invite.fileno()).st_mode
            if not stat.S_ISREG(mode) or mode & 0o077:
                raise ValueError('Use a private robot invite (chmod 600)')
            settings = json.load(invite)
        if not isinstance(settings, dict) or set(settings) != {'url', 'token'}:
            raise ValueError('Use the locally issued robot invite')
        return cls(**settings)

    def __post_init__(self):
        if not isinstance(self.url, str) or not self.url.startswith("wss://"):
            raise ValueError("Physical service requires an explicit TLS LiveKit endpoint")
        if not isinstance(self.token, str) or not self.token:
            raise ValueError("Private scoped token required")
        if self.room_name != ROOM:
            raise ValueError("Physical service cannot use camera-preview or simulation rooms")
        for name, low, high in (("connect_timeout_s", .1, 15.),
                ("cleanup_timeout_s", .1, 3.), ("health_interval_s", .01, .1)):
            value=getattr(self,name)
            if type(value) not in (int,float) or not low <= value <= high:
                raise ValueError("Unbounded service budget: "+name)


def owner_health(runtime):
    """Robot-local bridge fault observation, not synthesized hardware health."""
    bridge=getattr(runtime,"bridge",None)
    if bridge is None:
        raise ValueError("Runtime must expose its injected joint bridge health")
    state=bridge.state()
    if not isinstance(state,dict) or "fault" not in state:
        raise ValueError("Explicit owner health observation required")
    return state["fault"]


async def _monitor_owner(runtime,stop,health,interval):
    while not stop.is_set():
        fault=health(runtime)
        if inspect.isawaitable(fault):
            if inspect.iscoroutine(fault):fault.close()
            raise TypeError("Owner health observation must be bounded and synchronous")
        if fault is not None:
            raise RuntimeError("Physical owner fault latched")
        try:
            await asyncio.wait_for(stop.wait(),interval)
        except asyncio.TimeoutError:
            pass


async def _observe_registration(runtime, publisher, observer, stop, interval=.01):
    while not stop.is_set():
        sample=observer(runtime)
        if inspect.isawaitable(sample):
            if inspect.iscoroutine(sample):sample.close()
            raise TypeError("Measured registration observer must be bounded and synchronous")
        publisher.observe(sample)
        try:
            await asyncio.wait_for(stop.wait(),interval)
        except asyncio.TimeoutError:
            pass


async def serve(connection: ServiceConnection, runtime, stop: asyncio.Event, *,
                camera_producer: Callable | None = None, room_factory=None,
                health: Callable = owner_health, clock=None,
                registration_publisher=None, registered_camera_producer=None, registration_observer=None,
                diagnostics=None):
    """Connect and supervise one dedicated physical room until stop or failure.

    camera_producer(room, stop) is an injected asynchronous producer of actual
    registered camera pixels/metadata. It must close its own capture resources
    in finally and must not fabricate camera registration or robot observations.
    Its unexpected completion or failure stops this service. If omitted, this
    is observation-only and an execution-requested runtime is refused.

    For the registered path, supply registered_camera_producer(room, stop,
    offer_frame), registration_publisher identical to runtime.registration_source,
    and registration_observer(runtime) returning original complete JointSnapshots.
    The camera submits exact metadata/timing through offer_frame while publishing
    those same pixel IDs on media. Measured history runs at 100Hz, per-image
    proofs use robot.registration, and robot.state remains independently 20Hz.
    No latest-state camera pose is applied to an older decoded image.

    Runtime hooks must complete within approved owner bounds. asyncio timeouts
    cannot interrupt a blocked synchronous SDK/lock; the native owner must retain
    its independent expiry/stop. All task failures propagate after cleanup.
    """
    if not isinstance(connection,ServiceConnection) or not isinstance(stop,asyncio.Event):
        raise TypeError("Explicit service configuration and stop event required")
    if not callable(health) or (camera_producer is not None and not callable(camera_producer)):
        raise TypeError("Injected health/camera contracts required")
    registered=registered_camera_producer is not None
    if registered:
        if (camera_producer is not None or not callable(registered_camera_producer)
                or not callable(registration_observer)
                or registration_publisher is None
                or getattr(runtime,"registration_source",None) is not registration_publisher):
            raise ValueError("One registered camera, source observer and identical runtime binding required")
    elif registration_publisher is not None or registration_observer is not None:
        raise ValueError("Registration lane requires its per-frame registered camera producer")
    if camera_producer is None and not registered and getattr(runtime,"execution_requested",False):
        raise ValueError("Executing physical runtime requires its supervised actual-camera producer")
    if room_factory is None:
        from livekit import rtc
        room_factory=rtc.Room
    room=room_factory()
    owns_diagnostics=diagnostics is None
    trace_directory=Path(os.environ.get('TELEOP_TRACE_DIR') or Path.home()/'.local/state/feather-teleop/timing')
    diagnostics=diagnostics if diagnostics is not None else RuntimeDiagnostics(trace_directory)
    if hasattr(runtime,'diagnostics'):runtime.diagnostics=diagnostics
    bridge=getattr(runtime,'bridge',None)
    if hasattr(bridge,'diagnostics'):bridge.diagnostics=diagnostics
    diagnostics.record('service_start',0,executing=bool(getattr(runtime,'execution_requested',False)),registered_camera=registered)
    binding=None
    tasks=set()
    connected=False
    connection_attempted=False
    cleanup_errors=[]
    result_reason="operator_stop"
    try:
        if stop.is_set():
            return dict(reason="already_stopped",room=ROOM)
        connection_attempted=True
        await asyncio.wait_for(room.connect(connection.url,connection.token),connection.connect_timeout_s)
        connected=True
        kwargs={} if clock is None else dict(clock=clock)
        binding=PhysicalRoomBinding(room,runtime,session_id=connection.room_name,**kwargs)
        external_stop=asyncio.create_task(stop.wait())
        room_stop=asyncio.create_task(binding.stop_event.wait())
        monitor=asyncio.create_task(_monitor_owner(runtime,binding.stop_event,health,
                                                connection.health_interval_s))
        tasks.update((external_stop,room_stop,monitor,binding.state_task))
        producer=None
        if registered:
            tasks.add(asyncio.create_task(registration_publisher.run(room.local_participant,binding.stop_event)))
            tasks.add(asyncio.create_task(_observe_registration(runtime,registration_publisher,
                                          registration_observer,binding.stop_event)))
            awaitable=registered_camera_producer(room,binding.stop_event,registration_publisher.offer)
        elif camera_producer is not None:
            awaitable=camera_producer(room,binding.stop_event)
        else:
            awaitable=None
        if awaitable is not None:
            if not inspect.isawaitable(awaitable):
                raise TypeError("Camera producer must return an awaitable")
            producer=asyncio.create_task(awaitable)
            tasks.add(producer)
        done,_=await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
        # Exceptions outrank a simultaneous stop event. No false success result.
        for task in done:
            if not task.cancelled() and task.exception() is not None:
                task.result()
        if external_stop not in done and room_stop not in done:
            raise RuntimeError("Required physical service lane ended unexpectedly")
        result_reason="operator_stop" if external_stop in done else "room_stopped"
        return dict(reason=result_reason,room=ROOM)
    finally:
        if binding is not None:
            binding.stop_event.set()
            # Stop before cancellation so a failing producer cannot leave a target active.
            try:
                await asyncio.wait_for(binding.close(),connection.cleanup_timeout_s)
            except BaseException as exc:
                cleanup_errors.append(exc)
        else:
            try:
                runtime.stop("physical_service_connect_or_start_failed")
            except BaseException as exc:
                cleanup_errors.append(exc)
        for task in tasks:
            if not task.done():task.cancel()
        if tasks:
            try:
                await asyncio.wait_for(asyncio.gather(*tasks,return_exceptions=True),
                                       connection.cleanup_timeout_s)
            except BaseException as exc:
                cleanup_errors.append(exc)
        if registration_publisher is not None:
            try:
                registration_publisher.close()
            except BaseException as exc:
                cleanup_errors.append(exc)
        try:
            result=runtime.close()
            if inspect.isawaitable(result):
                await asyncio.wait_for(result,connection.cleanup_timeout_s)
        except BaseException as exc:
            cleanup_errors.append(exc)
        if connection_attempted:
            try:
                await asyncio.wait_for(room.disconnect(),connection.cleanup_timeout_s)
            except BaseException as exc:
                cleanup_errors.append(exc)
        diagnostics.record('service_end',0,reason=result_reason,cleanup_errors=len(cleanup_errors),
                           logging=diagnostics.status())
        if owns_diagnostics:diagnostics.close()
        if cleanup_errors:
            raise RuntimeError("Physical service cleanup failed; physical outcome requires attention") from cleanup_errors[0]
