"""Private loopback controls on the actual HTTP handler and locked RFC6455 library."""
import base64,http.client,json,threading,time
from dataclasses import replace
from pathlib import Path
import pytest
from websockets.sync.client import connect
from websockets.exceptions import ConnectionClosed,InvalidStatus
from test_http_view_retirement import endpoint
from test_http_keepalive import control

ROOT=Path(__file__).resolve().parents[1]
def setup_control():
 c=control();c['bootstrap']['ordinary_transport_policy']='ordered-websocket-v1';return c
def packet(name):
 rows=json.loads((ROOT/'operator/camera/test/control-wire-fixtures.json').read_text())
 return dict(kind='intent'if name=='intent'else'action',bytes=next(r['bytes_b64']for r in rows if r['name']==name))
def stream(state,origin='http://127.0.0.1:0'):
 return connect('ws://%s:%s/control-stream'%state['address'],origin=origin,subprotocols=['teleop-control-v1'],compression=None,open_timeout=1,close_timeout=.1,max_size=4096)
def auth(ws,state,headers=None):
 ws.send(json.dumps({'headers':state['headers'] if headers is None else headers}));assert json.loads(ws.recv(timeout=1))=={'ready':True}
def offer(ws,n,packets):ws.send(json.dumps({'request_id':n,'packets':packets}))

def test_idle_headset_keeps_stream_without_publishing_or_renewing_authority(monkeypatch):
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   auth(ws,state);time.sleep(2.2)
   assert c['endpoint'].action_sender.ordinary.empty()
   offer(ws,1,[packet('grip')])
   assert json.loads(ws.recv(timeout=1))=={'request_id':1,'offered':[True],'feedback':None}
   assert c['endpoint'].action_sender.ordinary.get_nowait()==base64.b64decode(packet('grip')['bytes'])

def test_refusal_reports_fixed_reason_without_echoing_identity(monkeypatch):
 with endpoint(monkeypatch,control=setup_control())as state:
  with stream(state)as ws:
   auth(ws,state);offer(ws,2,[])
   with pytest.raises(ConnectionClosed)as failure:ws.recv(timeout=1)
   assert failure.value.rcvd.code==1008
   assert failure.value.rcvd.reason=='control stream refused: ordered_stream_request_identity'

def test_unauthenticated_stream_still_expires_and_releases_its_only_slot(monkeypatch):
 with endpoint(monkeypatch,control=setup_control())as state:
  with stream(state)as ws:
   with pytest.raises(ConnectionClosed)as failure:ws.recv(timeout=2.5)
   assert failure.value.rcvd.reason=='control stream refused: TimeoutError'
  with stream(state)as ws:auth(ws,state)

def test_ordered_original_batches_receipts_and_actual_native_bytes(monkeypatch):
 c=setup_control()
 from queue import Queue
 from teleop_v2.loopback import ActionSender
 original=c['endpoint'].action_sender
 c['endpoint']=replace(c['endpoint'],action_sender=ActionSender(Queue(maxsize=256),original.priority,original.stop,original.ready))
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   auth(ws,state)
   for n in range(1,9):offer(ws,n,[packet('grip')]*20)
   for n in range(1,9):
    assert json.loads(ws.recv(timeout=1))=={'request_id':n,'offered':[True]*20,'feedback':None}
    assert [c['endpoint'].action_sender.ordinary.get_nowait()for _ in range(20)]==[base64.b64decode(packet('grip')['bytes'])]*20

def test_stalled_ordinary_stream_does_not_block_http_priority_or_ack_poll(monkeypatch):
 c=setup_control();entered=threading.Event();resume=threading.Event()
 def blocked(raw):entered.set();assert resume.wait(.11);return True
 c['endpoint']=replace(c['endpoint'],intent_sender=blocked)
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   auth(ws,state);offer(ws,1,[packet('intent')]);assert entered.wait(1)
   conn=http.client.HTTPConnection(*state['address'],timeout=1)
   try:
    conn.request('POST','/priority',json.dumps([packet('stop')]),{**state['headers'],'Content-Type':'application/octet-stream'})
    r=conn.getresponse();assert r.status==200 and json.loads(r.read())==[True]
    assert c['endpoint'].action_sender.priority.get_nowait()==base64.b64decode(packet('stop')['bytes'])
    conn.request('GET','/control',headers=state['headers']);r=conn.getresponse();assert r.status==200 and json.loads(r.read())['acks']==[]
   finally:resume.set();conn.close()
   assert json.loads(ws.recv(timeout=1))=={'request_id':1,'offered':[True],'feedback':None}

@pytest.mark.parametrize('key',['X-Teleop-Client-Bundle','X-Teleop-Client-Protocol','X-Teleop-Session-Epoch','X-Teleop-Document-Epoch'])
def test_identity_mismatch_never_offers_original(monkeypatch,key):
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   headers={**state['headers'],key:'bad'};ws.send(json.dumps({'headers':headers}))
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)
  assert c['endpoint'].action_sender.ordinary.empty()

@pytest.mark.parametrize('origin',[None,'http://foreign.invalid','http://127.0.0.1:1'])
def test_foreign_or_absent_origin_refused(monkeypatch,origin):
 with endpoint(monkeypatch,control=setup_control())as state:
  with pytest.raises(InvalidStatus):
   with stream(state,origin):pass

@pytest.mark.parametrize('value',[{'request_id':2,'packets':[]},{'request_id':True,'packets':[]},{'request_id':1,'packets':[packet('grip')]*21},{'request_id':1,'packets':[{'kind':'action','bytes':'!'}]}])
def test_bad_identity_or_batch_closes_without_delivery(monkeypatch,value):
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   auth(ws,state);ws.send(json.dumps(value))
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)
  assert c['endpoint'].action_sender.ordinary.empty()

def test_library_handles_fragmentation_ping_binary_and_size_limits(monkeypatch):
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   auth(ws,state);value=json.dumps({'request_id':1,'packets':[packet('grip')]})
   ws.send([value[:10],value[10:]]);assert json.loads(ws.recv(timeout=1))=={'request_id':1,'offered':[True],'feedback':None}
   assert ws.ping().wait(1)
   ws.send(b'binary')
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)
  with stream(state)as ws:
   auth(ws,state);ws.send(' '*32768)
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)

def test_one_stream_capacity_and_owned_shutdown_interrupt_idle_socket(monkeypatch):
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  ws=stream(state);auth(ws,state)
  try:
   with pytest.raises(InvalidStatus):
    with stream(state):pass
   state['stop'].set();state['thread'].join(1);assert not state['thread'].is_alive()
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)
  finally:ws.close()

def test_library_refuses_unmasked_frames_and_bad_upgrade(monkeypatch):
 import socket
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   auth(ws,state);ws.socket.sendall(b'\x81\x02{}')
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('GET','/control-stream',headers={'Origin':'http://127.0.0.1:0','Upgrade':'websocket','Connection':'Upgrade','Sec-WebSocket-Key':'not-valid','Sec-WebSocket-Version':'13','Sec-WebSocket-Protocol':'teleop-control-v1'})
   r=conn.getresponse();assert r.status==400;r.read()
  finally:conn.close()

def test_old_default_http_bootstrap_cannot_open_stream(monkeypatch):
 with endpoint(monkeypatch,control=control())as state:
  with pytest.raises(InvalidStatus):
   with stream(state):pass


def test_actual_javascript_transport_crosses_loopback_library_and_gateway(monkeypatch,tmp_path):
 import subprocess,os,shutil
 node=os.environ.get('TELEOP_NODE')or shutil.which('node')or 'node'
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  # Match the generated fixture bundle just as browser_assets does; adapter and
  # wire module bytes are exact proposed source. No plant/browser/GPU is started.
  for name in ['control-http.mjs','control-wire.mjs','latency-profile.mjs']:
   (tmp_path/name).write_bytes((ROOT/'operator/camera'/name).read_bytes())
  (tmp_path/'client-build.mjs').write_text('export const CLIENT_BUNDLE='+json.dumps(state['headers']['X-Teleop-Client-Bundle'])+';export const CLIENT_PROTOCOL='+json.dumps(state['headers']['X-Teleop-Client-Protocol'])+';')
  script=tmp_path/'integration.mjs'
  script.write_text("""import fs from 'node:fs';
import {ControlHttp} from './control-http.mjs';
const value=JSON.parse(fs.readFileSync(0,'utf8'));
globalThis.location={href:value.base};
const failures=[];
const http=new ControlHttp({ordinaryLanes:1,sessionEpoch:'native-session',onFailure:e=>failures.push(String(e)),
streamFactory:url=>new WebSocket(url,{protocols:['teleop-control-v1'],headers:{Origin:'http://127.0.0.1:0'}}),
fetcher:(path,options={})=>options.method?fetch(new URL(path,value.base),options):new Promise(()=>{})});
const packet=name=>Uint8Array.from(Buffer.from(value[name].bytes,'base64'));
try{
 http.start();for(let n=0;n<4;n++){http.sendAction(packet('grip'));await new Promise(r=>setTimeout(r,5));}
 http.sendAction(packet('stop'),true);
 const end=performance.now()+900;while(http.snapshot().delivered<5&&performance.now()<end)await new Promise(r=>setTimeout(r,2));
 console.log(JSON.stringify({snapshot:http.snapshot(),history:http.history,failures}));
 if(http.snapshot().delivered!==5||failures.length)process.exitCode=1;
}finally{http.close();}
""")
  request={'base':'http://%s:%s/'%state['address'],'grip':packet('grip'),'stop':packet('stop')}
  run=subprocess.run([node,str(script)],input=json.dumps(request),text=True,capture_output=True,timeout=3)
  assert run.returncode==0,(run.stdout,run.stderr)
  result=json.loads(run.stdout);assert result['snapshot']['delivered']==5 and not result['failures']
  assert len([r for r in result['history']if r['kind']=='offer-receipt'])==5
  assert all(r['path']=='/control-stream'for r in result['history']if r['kind']=='request-timing'and r['path']!='/priority')
  assert [c['endpoint'].action_sender.ordinary.get_nowait()for _ in range(4)]==[base64.b64decode(packet('grip')['bytes'])]*4
  assert c['endpoint'].action_sender.priority.get_nowait()==base64.b64decode(packet('stop')['bytes'])


def test_selected_stream_fences_unused_ordinary_http_ingress(monkeypatch):
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('POST','/control',json.dumps([packet('grip')]),{**state['headers'],'Content-Type':'application/octet-stream'})
   r=conn.getresponse();assert r.status==409 and r.getheader('Connection')=='close';r.read()
   assert c['endpoint'].action_sender.ordinary.empty()
  finally:conn.close()


def test_stream_receipt_carries_exact_original_feedback_without_consuming_ack_poll(monkeypatch):
 c=setup_control()
 try:rows=json.loads((ROOT/'operator/camera/test/fixtures/availability-original-feedback.json').read_text())
 except FileNotFoundError:pytest.skip('private historical original-feedback fixture not supplied')
 raw=base64.b64decode(rows['feedback'][-1]['bytes']);assert len(raw)<=1200
 with endpoint(monkeypatch,control=c)as state:
  c['endpoint'].feedback_in.put(raw)
  with stream(state)as ws:
   auth(ws,state)
   deadline=time.monotonic()+1
   for n in range(1,100):
    offer(ws,n,[packet('grip')]);reply=json.loads(ws.recv(timeout=1))
    if reply['feedback'] is not None:break
    assert time.monotonic()<deadline;time.sleep(.002)
   assert reply['feedback']==base64.b64encode(raw).decode()
   assert len(json.dumps(reply))<=4096
   conn=http.client.HTTPConnection(*state['address'],timeout=1)
   try:
    conn.request('GET','/control',headers=state['headers']);r=conn.getresponse();assert r.status==200
    assert json.loads(r.read())['feedback']==reply['feedback']
   finally:conn.close()


def test_control_stream_dependencies_load_before_readiness_not_first_upgrade(monkeypatch):
 import builtins
 original_import=builtins.__import__;loads=[]
 def observe(name,*args,**kwargs):
  if name=='operator_control_stream':loads.append(threading.get_ident())
  return original_import(name,*args,**kwargs)
 monkeypatch.setattr(builtins,'__import__',observe)
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  assert loads, 'control endpoint was ready before loading its stream dependencies'
  def forbid(name,*args,**kwargs):
   if name=='operator_control_stream':raise AssertionError('dependency loading on first upgrade')
   return original_import(name,*args,**kwargs)
  monkeypatch.setattr(builtins,'__import__',forbid)
  with stream(state)as ws:auth(ws,state)
  assert c['endpoint'].action_sender.ordinary.empty()
