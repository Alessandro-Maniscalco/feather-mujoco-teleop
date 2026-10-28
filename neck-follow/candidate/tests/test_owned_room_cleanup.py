"""Exact owned-room scope and bounded failure handling at shutdown only."""
import asyncio
import time
from types import SimpleNamespace

import pytest
from livekit import api
from teleop_v2.loopback import _delete_owned_room


@pytest.mark.parametrize('outcome', ['deleted', 'absent', 'denied', 'timeout'])
def test_owned_room_cleanup_closes_admin_client_and_preserves_errors(monkeypatch, outcome):
    calls=[]
    class Client:
        def __init__(self, url, **kwargs):
            assert url=='http://127.0.0.1:17880'
            assert kwargs['api_key']=='test-owned-key' and kwargs['api_secret']=='test-ephemeral-secret'
            assert kwargs['timeout'].total==2 and kwargs['failover'] is False
            self.room=SimpleNamespace(delete_room=self.delete)
        async def delete(self, request):
            calls.append(('delete',request.room))
            if outcome=='absent':raise api.TwirpError('not_found','absent',status=404)
            if outcome=='denied':raise api.TwirpError('permission_denied','denied',status=403)
            if outcome=='timeout':await asyncio.sleep(10)
        async def aclose(self):calls.append(('closed',))
    monkeypatch.setattr(api,'LiveKitAPI',Client)
    start=time.monotonic()
    coro=_delete_owned_room('route-0123456789abcdef','test-owned-key','test-ephemeral-secret')
    if outcome in ('deleted','absent'):
        assert asyncio.run(coro)==('deleted' if outcome=='deleted' else 'already_absent')
    else:
        with pytest.raises(TimeoutError if outcome=='timeout' else api.TwirpError):asyncio.run(coro)
    assert calls==[('delete','route-0123456789abcdef'),('closed',)]
    assert time.monotonic()-start<3


@pytest.mark.parametrize('room', ['shared-room','route-','route-'+'a'*17,None])
def test_invalid_room_never_constructs_api_client(monkeypatch,room):
    def forbidden(*args,**kwargs):raise AssertionError('unowned admin client created')
    monkeypatch.setattr(api,'LiveKitAPI',forbidden)
    with pytest.raises(ValueError):asyncio.run(_delete_owned_room(room,'test-key','test-secret'))
