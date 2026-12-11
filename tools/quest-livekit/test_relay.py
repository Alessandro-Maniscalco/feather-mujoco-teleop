import asyncio
from types import SimpleNamespace

from livekit import api
import pytest

from relay import CLOSE, CREDIT, DATA, HEADER, TOPIC, Connection, Relay, issue, read_private


def test_invites_use_one_room_with_distinct_restricted_roles(tmp_path):
    key, secret = 'test-api-key', 'private-test-secret' * 2
    target = tmp_path / 'invites'
    issue('wss://test-project.livekit.cloud', key, secret, target, 15)
    verifier = api.TokenVerifier(key, secret)
    claims = []
    for role in ('host', 'operator'):
        path = target / f'{role}.json'
        assert path.stat().st_mode & 0o777 == 0o600
        invite = read_private(path)
        assert set(invite) == {'url', 'token'}
        assert secret not in path.read_text()
        claim = verifier.verify(invite['token'])
        assert claim.identity == role
        assert claim.video.room_join is True
        assert claim.video.can_publish_data is True
        assert claim.video.can_publish is False
        assert claim.video.can_subscribe is False
        assert claim.video.room_admin is None
        claims.append(claim)
    assert claims[0].video.room == claims[1].video.room
    with pytest.raises(FileExistsError):
        issue('wss://test-project.livekit.cloud', key, secret, target, 15)


def test_cleartext_remote_signaling_is_rejected(tmp_path):
    target = tmp_path / 'invites'
    with pytest.raises(ValueError, match='wss://'):
        issue('ws://192.168.1.2:7880', 'test-api-key', 'secret', target, 15)
    assert not target.exists()


def test_feather_invites_match_the_existing_robot_and_unity_room(tmp_path):
    key, secret = 'test-api-key', 'private-test-secret' * 2
    target = tmp_path / 'direct'
    issue('wss://test-project.livekit.cloud', key, secret, target, 5, target='feather')
    verify = api.TokenVerifier(key, secret).verify
    robot = read_private(target / 'robot.json')
    quest = read_private(target / 'connection.json')
    assert quest['robot_id'] == 'carm-robot' and quest['use_direct_livekit'] is True
    direct = quest['direct_livekit']
    assert direct['livekit_url'] == robot['url']
    assert direct['room'] == 'feather-carm-physical-robot'
    for invite, identity, publish, subscribe in ((robot, 'ajux-carm-robot', True, False),
                                                  (direct, 'operator', False, True)):
        claim = verify(invite['token'])
        assert claim.identity == identity
        assert claim.video.room == direct['room']
        assert (claim.video.can_publish, claim.video.can_subscribe, claim.video.can_publish_data) == (publish, subscribe, True)


def test_relay_rejects_old_peers_and_drops_invalid_or_closed_connections():
    async def exercise():
        peer = SimpleNamespace(identity='host', sid='current-host')
        relay = Relay(SimpleNamespace(remote_participants={'host': peer}), 'operator')
        connection_id = b'x' * 16
        pending = asyncio.create_task(asyncio.sleep(60))
        connection = relay.connections[connection_id] = Connection(task=pending)

        def packet(sender, operation, value, data=b''):
            return SimpleNamespace(topic=TOPIC, participant=sender,
                data=HEADER.pack(connection_id, operation, value) + data)

        relay.receive(packet(SimpleNamespace(identity='host', sid='retired-host'), DATA, 0, b'stale'))
        assert connection.incoming.empty()
        relay.receive(packet(peer, DATA, 0, b'current'))
        assert connection.incoming.get_nowait() == b'current'
        connection.sent = 1
        relay.receive(packet(peer, CREDIT, 1))
        assert connection.acknowledged == 1
        relay.receive(packet(peer, DATA, 2, b'missing previous packet'))
        assert not relay.connections
        with pytest.raises(asyncio.CancelledError):
            await pending
        relay.receive(packet(peer, CLOSE, 0))
        assert not relay.connections

    asyncio.run(exercise())
