#!/usr/bin/env python3
"""Relay the Feather browser endpoint between two authenticated LiveKit peers."""

import argparse
import asyncio
from contextlib import suppress
from dataclasses import dataclass, field
from datetime import timedelta
import json
import os
from pathlib import Path
import secrets
import signal
import stat
from struct import Struct
import sys
from urllib.parse import urlsplit

from livekit import api, rtc
from livekit.rtc.participant import PublishDataError

TOPIC = 'feather.quest.browser.v1'
PORT = 17890
MAX_CONNECTIONS = 12
PAYLOAD = 12_000
WINDOW = 64
TIMEOUT = 4
PHYSICAL_ROOM = 'feather-carm-physical-robot'
HEADER = Struct('!16sBI')
OPEN, DATA, CREDIT, CLOSE = range(1, 5)


def endpoint(url):
    parts = urlsplit(url)
    if (not parts.hostname or parts.username or parts.password or parts.path not in ('', '/')
            or parts.query or parts.fragment):
        raise ValueError('Use the LiveKit project URL without a path or credentials')
    if parts.scheme == 'wss':
        return url
    if parts.scheme == 'ws' and parts.hostname in ('127.0.0.1', 'localhost'):
        return url
    raise ValueError('Use a wss:// URL or a loopback LiveKit test server')


def write_private(path, value):
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w') as handle:
        json.dump(value, handle)
        handle.write('\n')


def read_private(path):
    with path.open() as handle:
        mode = os.fstat(handle.fileno()).st_mode
        if not stat.S_ISREG(mode) or mode & 0o077:
            raise ValueError('The session file must be private (chmod 600)')
        return json.load(handle)


def issue(url, key, secret, output, minutes, *, target='sim'):
    if not (key and secret and 1 <= minutes <= 120):
        raise ValueError('LiveKit API credentials and a 1–120 minute join lifetime are required')
    url = endpoint(url)

    def token(room, identity, *, publish=False, subscribe=False):
        grants = api.VideoGrants(room_join=True, room=room, can_publish=publish,
                                 can_subscribe=subscribe, can_publish_data=True)
        return api.AccessToken(key, secret).with_identity(identity).with_ttl(
            timedelta(minutes=minutes)).with_grants(grants).to_jwt()

    if target == 'sim':
        room = 'feather-quest-' + secrets.token_hex(16)
        invites = {f'{role}.json': {'url': url, 'token': token(room, role)} for role in ('host', 'operator')}
    elif target == 'feather' and url.startswith('wss://'):
        invites = {
            'robot.json': {'url': url, 'token': token(PHYSICAL_ROOM, 'ajux-carm-robot', publish=True)},
            'connection.json': {'robot_id': 'carm-robot', 'use_direct_livekit': True, 'direct_livekit': {
                'room': PHYSICAL_ROOM, 'livekit_url': url, 'token': token(PHYSICAL_ROOM, 'operator', subscribe=True)}},
        }
    else:
        raise ValueError('Direct Feather requires an explicit wss:// LiveKit endpoint')
    output.mkdir(mode=0o700)
    for filename, invite in invites.items():
        write_private(output / filename, invite)


@dataclass
class Connection:
    incoming: asyncio.Queue = field(default_factory=lambda: asyncio.Queue(WINDOW))
    credit: asyncio.Event = field(default_factory=asyncio.Event)
    sent: int = 0
    acknowledged: int = 0
    received: int = 0
    task: asyncio.Task | None = None


class Relay:
    def __init__(self, room, role):
        self.room = room
        self.role = role
        self.peer = 'operator' if role == 'host' else 'host'
        self.connections = {}

    def drop(self, connection_id):
        connection = self.connections.pop(connection_id, None)
        if connection is not None:
            connection.task.cancel()

    def drop_all(self, *_):
        for connection_id in tuple(self.connections):
            self.drop(connection_id)

    async def publish(self, connection_id, operation, value=0, raw=b''):
        await asyncio.wait_for(self.room.local_participant.publish_data(
            HEADER.pack(connection_id, operation, value) + raw,
            reliable=True, destination_identities=[self.peer], topic=TOPIC), TIMEOUT)

    def receive(self, packet):
        current = self.room.remote_participants.get(self.peer)
        if (packet.topic != TOPIC or current is None or packet.participant is None
                or packet.participant.identity != self.peer or packet.participant.sid != current.sid
                or not HEADER.size <= len(packet.data) <= HEADER.size + PAYLOAD):
            return
        connection_id, operation, value = HEADER.unpack_from(packet.data)
        raw = packet.data[HEADER.size:]
        connection = self.connections.get(connection_id)
        if operation == OPEN:
            if (self.role == 'host' and connection is None and not raw and value == 0
                    and len(self.connections) < MAX_CONNECTIONS):
                connection = self.connections[connection_id] = Connection()
                connection.task = asyncio.create_task(self.run(connection_id, connection))
            return
        if connection is None:
            return
        if operation == DATA and raw and value == connection.received and not connection.incoming.full():
            connection.received += 1
            connection.incoming.put_nowait(raw)
        elif operation == CREDIT and not raw and connection.acknowledged < value <= connection.sent:
            connection.acknowledged = value
            connection.credit.set()
        else:
            self.drop(connection_id)

    async def accept(self, reader, writer):
        if len(self.connections) >= MAX_CONNECTIONS or self.peer not in self.room.remote_participants:
            writer.close()
            with suppress(OSError):
                await writer.wait_closed()
            return
        connection_id = secrets.token_bytes(16)
        connection = self.connections[connection_id] = Connection(task=asyncio.current_task())
        await self.run(connection_id, connection, (reader, writer))

    async def run(self, connection_id, connection, browser=None):
        writer = browser[1] if browser else None
        completed = False
        try:
            if browser is None:
                reader, writer = await asyncio.wait_for(asyncio.open_connection('127.0.0.1', PORT), TIMEOUT)
            else:
                reader = browser[0]
                await self.publish(connection_id, OPEN)
            await self.exchange(connection_id, connection, reader, writer)
            completed = True
        except (TimeoutError, OSError, PublishDataError):
            pass
        finally:
            if writer is not None:
                if completed:
                    writer.close()
                else:
                    writer.transport.abort()
            if self.connections.pop(connection_id, None) is not None:
                with suppress(TimeoutError, OSError, PublishDataError):
                    await self.publish(connection_id, CLOSE)

    async def exchange(self, connection_id, connection, reader, writer):
        async def wait_for_credit(minimum):
            while connection.acknowledged < minimum:
                connection.credit.clear()
                await asyncio.wait_for(connection.credit.wait(), TIMEOUT)

        async def send():
            while True:
                await wait_for_credit(connection.sent - WINDOW + 1)
                raw = await reader.read(PAYLOAD)
                if not raw:
                    await wait_for_credit(connection.sent)
                    return
                sequence = connection.sent
                connection.sent += 1
                await self.publish(connection_id, DATA, sequence, raw)

        async def receive():
            consumed = 0
            while True:
                writer.write(await connection.incoming.get())
                await asyncio.wait_for(writer.drain(), TIMEOUT)
                consumed += 1
                if consumed % 8 == 0 or connection.incoming.empty():
                    await self.publish(connection_id, CREDIT, consumed)

        sender = asyncio.create_task(send())
        receiver = asyncio.create_task(receive())
        try:
            done, _ = await asyncio.wait((sender, receiver), return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        finally:
            for task in (sender, receiver):
                task.cancel()
            await asyncio.gather(sender, receiver, return_exceptions=True)


async def serve(role, invite, listen_port):
    if not isinstance(invite, dict) or set(invite) != {'url', 'token'} or not all(
            isinstance(value, str) and value for value in invite.values()):
        raise ValueError('Use the private session file created by the issue command')
    # The pinned LiveKit SDK needs process-owned teardown even after a failed join.
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'neck-follow/candidate/src'))
    from teleop_v2.transport import LiveKitOwner, NativeProcessOwner

    native = NativeProcessOwner()
    room = rtc.Room()
    owner = LiveKitOwner(room)
    relay = Relay(room, role)
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    loop.add_signal_handler(signal.SIGTERM, stop.set)
    room.on('data_received', relay.receive)
    room.on('reconnecting', relay.drop_all)

    @room.on('participant_disconnected')
    def peer_left(participant):
        if participant.identity == relay.peer:
            relay.drop_all()

    @room.on('disconnected')
    def disconnected(_):
        relay.drop_all()
        stop.set()

    server = None
    try:
        await room.connect(endpoint(invite['url']), invite['token'],
                           options=rtc.RoomOptions(auto_subscribe=False, connect_timeout=15))
        if room.local_participant.identity != role:
            raise ValueError('The session file was issued for the other role')
        if role == 'operator':
            server = await asyncio.start_server(relay.accept, '127.0.0.1', listen_port, limit=PAYLOAD * 2)
        print(f'Feather LiveKit {role} joined; Ctrl-C to end the session.', flush=True)
        await stop.wait()
    finally:
        try:
            if server is not None:
                server.close()
                await server.wait_closed()
            sessions = tuple(connection.task for connection in relay.connections.values())
            relay.drop_all()
            await asyncio.gather(*sessions, return_exceptions=True)
        finally:
            await owner.close()
            native.close([owner])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    signer = commands.add_parser('issue', help='Create two private, room-scoped session files')
    signer.add_argument('--output', type=Path, required=True)
    signer.add_argument('--minutes', type=int, default=30)
    signer.add_argument('--target', choices=('sim', 'feather'), default='sim')
    for role in ('host', 'operator'):
        command = commands.add_parser(role)
        command.add_argument('--session', type=Path, required=True)
        if role == 'operator':
            command.add_argument('--port', default=PORT, type=int, choices=(PORT, 17894))
    args = parser.parse_args()
    try:
        if args.command == 'issue':
            issue(os.environ.get('LIVEKIT_URL', ''), os.environ.get('LIVEKIT_API_KEY'),
                  os.environ.get('LIVEKIT_API_SECRET'), args.output, args.minutes, target=args.target)
        else:
            asyncio.run(serve(args.command, read_private(args.session), getattr(args, 'port', PORT)))
    except KeyboardInterrupt:
        return 130
    except rtc.ConnectError:
        parser.exit(1, 'LiveKit connection failed. Check the URL, session expiry and network.\n')
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
