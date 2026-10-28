"""Whole-room retirement avoids the pinned SDK's failed-unpublish queue path."""
import asyncio
import os
from types import SimpleNamespace

import pytest

from teleop_v2.transport import LiveKitOwner, NativeProcessOwner, close_room_owners


def test_room_retirement_avoids_actual_sdk_unpublish_error_queue(monkeypatch):
    from livekit.rtc import participant as sdk
    from livekit.rtc._utils import BroadcastQueue

    async def scenario():
        events = []
        queue = BroadcastQueue()
        orphan_tasks = []

        class Handle:
            handle = 42
            def __init__(self, name):
                self.name = name
                self.disposed = False
            def dispose(self):
                assert not self.disposed
                self.disposed = True
                events.append(self.name)

        # These are the real LocalParticipant and BroadcastQueue used by the
        # preserved failure reproducer. Any unpublish would poison the join.
        participant = sdk.LocalParticipant.__new__(sdk.LocalParticipant)
        participant._ffi_handle = Handle("participant")
        participant._room_queue = queue
        participant._track_publications = {"owned-track": SimpleNamespace(track=None)}

        async def failed_event():
            queue.put_nowait(SimpleNamespace(unpublish_track=SimpleNamespace(
                async_id=1, error="reproduced SDK error")))
            await queue.join()

        def request(_request):
            orphan_tasks.append(asyncio.create_task(failed_event()))
            return SimpleNamespace(unpublish_track=SimpleNamespace(async_id=1))

        monkeypatch.setattr(sdk, "FfiClient", SimpleNamespace(instance=SimpleNamespace(request=request)))

        class Room:
            _local_participant = participant
            remote_participants = {}
            _ffi_handle = Handle("room")
            def isconnected(self):
                return True
            async def disconnect(self):
                assert not owner.callbacks.active
                events.append("disconnect")
                if orphan_tasks:
                    await orphan_tasks[0]

        class Source:
            async def aclose(self):
                assert "room_disconnected" in owner.phases
                events.append("source")

        owner = LiveKitOwner(Room(), timeout_s=.02)
        owner.sources.append(Source())
        owner.retain(participant, participant)  # duplicate ownership snapshots
        try:
            await owner.close()
            await owner.close()
            assert not orphan_tasks
            assert queue.len_subscribers() == 0
            assert events == ["disconnect", "source", "participant", "room"]
            assert owner.phases == ["callbacks_retired", "room_disconnected",
                                    "source_closed", "owned_handles_released"]
        finally:
            for task in orphan_tasks:
                task.cancel()
            await asyncio.gather(*orphan_tasks, return_exceptions=True)

    asyncio.run(scenario())


@pytest.mark.parametrize("failed_index", [0, 1])
def test_both_rooms_fenced_and_attempted_but_global_disposal_blocked_on_failure(failed_index):
    async def scenario():
        events = []
        owners = []

        class Room:
            _local_participant = None
            remote_participants = {}
            def __init__(self, index):
                self.index = index
                self._ffi_handle = SimpleNamespace(dispose=lambda: events.append((index, "dispose")))
            async def disconnect(self):
                assert all(not owner.callbacks.active for owner in owners)
                events.append((self.index, "disconnect"))
                if self.index == failed_index:
                    raise OSError("controlled disconnect failure")

        owners.extend(LiveKitOwner(Room(index)) for index in range(2))
        process = NativeProcessOwner.__new__(NativeProcessOwner)
        process.pid = os.getpid()
        process.closed = False
        process.client = SimpleNamespace(_ffi_lib=SimpleNamespace(
            livekit_ffi_dispose=lambda: events.append("global_dispose")))
        with pytest.raises(ExceptionGroup, match="room owner teardown incomplete"):
            await close_room_owners(owners)
        assert [x for x in events if x[1] == "disconnect"] == [(1, "disconnect"), (0, "disconnect")]
        assert (failed_index, "dispose") not in events
        assert (1-failed_index, "dispose") in events
        with pytest.raises(RuntimeError, match="close every room"):
            process.close(owners)
        assert "global_dispose" not in events

    asyncio.run(scenario())


def test_stalled_room_keeps_source_and_native_handles_alive():
    async def scenario():
        events = []
        class Room:
            _local_participant = None
            remote_participants = {}
            _ffi_handle = SimpleNamespace(dispose=lambda: events.append("handle"))
            async def disconnect(self):
                await asyncio.Event().wait()
        class Source:
            async def aclose(self):
                events.append("source")
        owner = LiveKitOwner(Room(), timeout_s=.01)
        owner.sources.append(Source())
        with pytest.raises(RuntimeError, match="room_disconnected.*TimeoutError"):
            await asyncio.wait_for(owner.close(), .1)
        assert events == []
        assert "owned_handles_released" not in owner.phases
    asyncio.run(scenario())
