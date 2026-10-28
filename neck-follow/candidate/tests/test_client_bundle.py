"""Real HTTP cache fence controls; no native route or browser acceptance."""
import json
from pathlib import Path
from queue import Empty,Queue
import sys,threading,time
import urllib.request,urllib.error
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import operator_view as m

def assets():
    value={'/':(b'page','text/html'),'/app.mjs':(b'original code','text/javascript')}
    identity,module=m.client_identity(value,verify=False)
    value['/client-build.mjs']=(module,'text/javascript')
    return value,identity

def test_bundle_binds_every_served_asset_and_never_hashes_itself():
    value,identity=assets()
    assert m.client_identity(value)[0]==identity
    assert len(identity['client_bundle'])==64
    for path in value:
        changed=dict(value);data,kind=changed[path];changed[path]=(data+b'changed',kind)
        with pytest.raises(ValueError,match='explicit_client_bundle_required'):m.client_identity(changed)
    assert m.client_identity(dict(reversed(list(value.items()))))[0]==identity
    changed=dict(value);changed['/vendor/new.js']=(b'new','text/javascript')
    with pytest.raises(ValueError):m.client_identity(changed)

def test_current_frontend_has_one_generated_build_module_in_explicit_assets():
    value=m.browser_assets(ROOT)
    identity,module=m.client_identity(value)
    assert len(value)<=20 and {'/control-owner.mjs','/avc-packet.mjs','/worker-rgb-decoder.mjs','/rgb-decode-worker.mjs'}<=set(value)
    assert b'0'*64 not in module and identity['client_protocol']==m.CLIENT_PROTOCOL
    assert value['/client-build.mjs'][0]!= (ROOT/'operator/camera/client-build.mjs').read_bytes()

def test_stale_or_missing_build_never_reaches_control_or_clock_owner(monkeypatch):
    import operator_gateway
    calls=[];bound=Queue();original=m.ThreadingHTTPServer
    class Server(original):
        def __init__(self,address,handler):
            super().__init__(('127.0.0.1',0),handler);bound.put(self.server_address)
    class Receiver:
        def get_nowait(self):raise Empty
    class Report:
        def put_nowait(self,value):self.value=value
    class Gateway:
        bootstrap={'stamp':{'session_epoch':'native-session'}}
        counts={};failure=None
        def __init__(self,control):pass
        def run(self,stop):stop.wait()
        def retire(self):pass
        def poll(self):calls.append('poll');return dict(acks=[],feedback=None,failure=None)
        def send(self,raw,priority=False):calls.append(('send',priority,raw));return [True]
        def confirm(self,raw):calls.append(('confirm',raw))
        def clock(self,sent):calls.append(('clock',sent));return dict(localSent=sent)
    monkeypatch.setattr(m,'ThreadingHTTPServer',Server)
    monkeypatch.setattr(operator_gateway,'OperatorGateway',Gateway)
    value,identity=assets();stop,ready,report=threading.Event(),threading.Event(),Report()
    thread=threading.Thread(target=m._view_loop,args=(Receiver(),value,dict(model='model',mount='mount',profile='profile'),0,stop,ready,report,{},None,Queue(maxsize=8)))
    thread.start();address=bound.get(timeout=2);base='http://127.0.0.1:'+str(address[1])
    def request(path,headers={},data=None):
        return urllib.request.urlopen(urllib.request.Request(base+path,headers=headers,data=data),timeout=2)
    good={'X-Teleop-Client-Bundle':identity['client_bundle'],'X-Teleop-Client-Protocol':identity['client_protocol'],
          'X-Teleop-Session-Epoch':'native-session','X-Teleop-Document-Epoch':'a'*32}
    try:
        assert ready.wait(2)
        with request('/session')as response:
            session=json.loads(response.read());assert response.headers['Cache-Control']=='no-store'
        assert all(session[k]==v for k,v in identity.items()) and not session['viewOnly']
        for wrong in ({},{**good,'X-Teleop-Client-Bundle':'0'*64},{**good,'X-Teleop-Client-Protocol':'old'},
                      {**good,'X-Teleop-Session-Epoch':'retired-session'},
                      {k:v for k,v in good.items()if k!='X-Teleop-Document-Epoch'},
                      {**good,'X-Teleop-Document-Epoch':'malformed'},
                      {k:v for k,v in good.items()if k!='X-Teleop-Session-Epoch'}):
            for path in ('/control','/clock?sent=1','/priority','/clock-confirm'):
                post=path in('/priority','/clock-confirm')
                with pytest.raises(urllib.error.HTTPError)as error:
                    request(path,{**wrong,**({'Content-Type':'application/octet-stream'}if post else{})},b'[]'if post else None)
                assert error.value.code==409
        assert not calls
        with request('/control',good)as response:assert response.status==200
        # A second live document cannot steal polling, clock or action ingress.
        before=list(calls)
        for path in ('/control','/clock?sent=1','/priority','/clock-confirm'):
            post=path in('/priority','/clock-confirm')
            headers={**good,'X-Teleop-Document-Epoch':'b'*32,**({'Content-Type':'application/octet-stream'}if post else{})}
            with pytest.raises(urllib.error.HTTPError)as error:request(path,headers,b'[]'if post else None)
            assert error.value.code==409
        assert calls==before
        with request('/clock?sent=1',good)as response:assert json.loads(response.read())['localSent']=='1'
        for path in('/control','/priority','/clock-confirm'):
            with request(path,{**good,'Content-Type':'application/octet-stream'},b'[]')as response:assert response.status==200
        assert calls==['poll',('clock','1'),('send',False,[]),('send',True,[]),('confirm',b'[]')]
    finally:stop.set();thread.join(2)
    assert not thread.is_alive() and report.value['control']['reader_closed']
