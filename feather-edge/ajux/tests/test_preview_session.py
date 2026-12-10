import json
import threading
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import jwt
import pytest
from feather_teleop_ajux.preview_session import issue, server, ROOM


@pytest.fixture
def config():
    return dict(LIVEKIT_API_KEY='fixture', LIVEKIT_API_SECRET='fixture-test-key-'*3,
                LIVEKIT_URL='ws://10.1.10.254:7880', operator_password='fixture-password')


def test_token_cannot_publish_media_and_room_is_camera_only(config):
    reply=issue(config, dict(robot_id='carm-preview',password=config['operator_password']))
    claims=jwt.decode(reply['token'],config['LIVEKIT_API_SECRET'],algorithms=['HS256'])
    assert claims['video']['room']==ROOM
    assert claims['video']['canPublish'] is False
    assert claims['video']['canSubscribe'] is True
    assert claims['sub']=='operator' and claims['exp']-claims['nbf']==600


@pytest.mark.parametrize('payload', [
    {}, {'robot_id':'carm-robot','password':'fixture-password'},
    {'robot_id':'carm-sim','password':'fixture-password'},
    {'robot_id':'carm-preview','password':'wrong'},
    {'robot_id':'carm-preview','password':True},
    {'robot_id':'carm-preview','password':'fixture-password','enable':True}])
def test_no_physical_login_or_permission_flags(config,payload):
    with pytest.raises(ValueError):issue(config,payload)


def test_http_loopback_login_and_bounded_requests(config):
    service=server(config,0);thread=threading.Thread(target=service.serve_forever,daemon=True);thread.start()
    url='http://127.0.0.1:'+str(service.server_port)+'/api/session/token/operator'
    try:
        r=urlopen(Request(url,data=json.dumps(dict(robot_id='carm-preview',password=config['operator_password'])).encode(),headers={'Content-Type':'application/json'}))
        assert r.status==200 and r.headers['Cache-Control']=='no-store'
        with pytest.raises(HTTPError):urlopen(Request(url,data=b'x'*2049))
        assert service.server_address[0]=='127.0.0.1'
    finally:service.shutdown();service.server_close();thread.join(1)
