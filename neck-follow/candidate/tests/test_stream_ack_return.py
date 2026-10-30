"""Selected exact-owner ACK return on real bounded gateway/HTTP/WebSocket paths."""
import base64,json,threading,time,http.client,subprocess,os,hashlib
from pathlib import Path
from dataclasses import replace
from queue import Queue,Empty
import pytest
from websockets.exceptions import ConnectionClosed
from test_operator_control_stream import setup_control,auth,offer,packet
from websockets.sync.client import connect
def stream(state):
 return connect("ws://%s:%s/control-stream"%state["address"],origin="http://127.0.0.1:0",subprotocols=["teleop-control-v1"],compression=None,open_timeout=1,close_timeout=.1,max_size=32767)
from test_http_view_retirement import endpoint
from test_operator_gateway import module
from test_operator_stream_policy import rig,BrowserActions,SimulationProfile,SimpleNamespace,PROFILES,OLD
ROOT=Path(__file__).resolve().parents[1]
POLICY='ordered-stream-receipts-v1'
CLOUD='normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json'
from synthetic_stream_ack import synthetic_ack
SYNTHETIC=(ROOT/'tests/synthetic_stream_ack.json').read_bytes().rstrip(b'\n')
RAW=synthetic_ack()
assert RAW==SYNTHETIC  # Generated solely from fabricated literals.
HISTORICAL=ROOT/'tests/fixtures/stream_ack_v7.json'
try:HISTORICAL.stat()
except FileNotFoundError:HISTORICAL_AVAILABLE=False
else:HISTORICAL_AVAILABLE=True
def selected():
 c=setup_control();c['bootstrap']['ack_return_policy']=POLICY;return c

def wait_for(check):
 end=time.monotonic()+1
 while not check():
  assert time.monotonic()<end;time.sleep(.002)

def capture(monkeypatch):
 import operator_gateway
 made=[];base=operator_gateway.OperatorGateway
 class Gateway(base):
  def __init__(self,*args):super().__init__(*args);made.append(self)
 monkeypatch.setattr(operator_gateway,'OperatorGateway',Gateway)
 return made

def assert_ack_goes_only_to_stream_and_in_order(monkeypatch,original):
 c=selected();made=capture(monkeypatch)
 with endpoint(monkeypatch,control=c)as state:
  for n in range(20):c['endpoint'].ack_receiver.put(('simulator',original+bytes([32])*n))
  wait_for(lambda:made[0].counts['acks']==20)
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('GET','/control',headers=state['headers']);r=conn.getresponse();assert r.status==200 and json.loads(r.read())['acks']==[]
   assert made[0].acks.qsize()==20
   with stream(state)as ws:
    auth(ws,state)
    for request,count in ((1,16),(2,4),(3,0)):
     offer(ws,request,[packet('grip')]);reply=json.loads(ws.recv(timeout=1));assert len(reply['acks'])==count
     start=0 if request==1 else 16
     assert [base64.b64decode(a['bytes'])for a in reply['acks']]==[original+b' '*n for n in range(start,start+count)]
     assert all(a['sender']=='simulator'for a in reply['acks'])
  finally:conn.close()
 assert made[0].counts['ack_losses']==0

def test_fabricated_ack_goes_only_to_stream_and_in_order(monkeypatch):
 assert_ack_goes_only_to_stream_and_in_order(monkeypatch,RAW)

@pytest.mark.skipif(not HISTORICAL_AVAILABLE,reason='original V7 ACK is private and absent')
def test_exact_original_v7_ack_goes_only_to_stream_and_in_order(monkeypatch):
 original=HISTORICAL.read_bytes().rstrip(b'\n')
 assert hashlib.sha256(original).hexdigest()=='3c72a2e3a413f3db1ca45d64ea4d6df375e8906fcd3f734cac968bbcbf56cf84'
 assert_ack_goes_only_to_stream_and_in_order(monkeypatch,original)

def test_maximum_ack_count_and_escaped_sender_fit_existing_message_cap(monkeypatch):
 c=selected();made=capture(monkeypatch)
 with endpoint(monkeypatch,control=c)as state:
  for _ in range(16):c['endpoint'].ack_receiver.put(('"'*128,b'x'*1200))
  wait_for(lambda:made[0].counts['acks']==16)
  made[0].latest_feedback='eA=='*400
  with stream(state)as ws:
   # The real library client uses the selected32767B receive ceiling.
   ws.protocol.max_size=32767
   auth(ws,state);offer(ws,1,[packet('grip')]*20);raw=ws.recv(timeout=1)
   assert len(raw.encode())<=32767 and len(json.loads(raw)['acks'])==16

def test_existing_queue_overflow_is_explicit_failure_and_stop_still_offers(monkeypatch):
 c=selected();made=capture(monkeypatch)
 with endpoint(monkeypatch,control=c)as state:
  for _ in range(129):c['endpoint'].ack_receiver.put(('simulator',RAW))
  wait_for(lambda:made[0].counts['acks']==129)
  assert made[0].counts['ack_losses']==1 and made[0].failure=='native_ack_return_overflow'
  with stream(state)as ws:
   auth(ws,state);offer(ws,1,[packet('grip')])
   with pytest.raises(ConnectionClosed)as failure:ws.recv(timeout=1)
   assert 'native_ack_return_failed'in failure.value.rcvd.reason
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('POST','/priority',json.dumps([packet('stop')]),{**state['headers'],'Content-Type':'application/octet-stream'})
   r=conn.getresponse();assert r.status==200 and json.loads(r.read())==[True]
   assert c['endpoint'].action_sender.priority.get_nowait()==base64.b64decode(packet('stop')['bytes'])
  finally:conn.close()
  # Preserve the original error assertion above; fixture teardown expects clean.
  made[0].failure=None

@pytest.mark.parametrize('sender,raw',[('',b'x'),('a'*129,b'x'),('bad\n',b'x'),('simulator',b''),('simulator',b'x'*1201)])
def test_malformed_native_ack_is_refused_before_receipt(sender,raw):
 c=selected();g=module.OperatorGateway(c);stop=threading.Event();c['endpoint'].ack_receiver.put((sender,raw))
 t=threading.Thread(target=g.run,args=(stop,));t.start()
 try:
  wait_for(lambda:g.counts['acks']==1)
  assert g.acks.empty()and g.failure=='bounded_native_ack_required'and g.counts['ack_losses']==1
 finally:stop.set();t.join(1);assert not t.is_alive()

def test_legacy_poll_route_and_retirement_and_one_native_consumer():
 class Reader(Queue):
  def __init__(self):super().__init__();self.threads=set()
  def get_nowait(self):self.threads.add(threading.get_ident());return super().get_nowait()
 for choose in (False,True):
  c=selected()if choose else setup_control();reader=Reader();c['endpoint']=replace(c['endpoint'],ack_receiver=reader)
  g=module.OperatorGateway(c);stop=threading.Event();t=threading.Thread(target=g.run,args=(stop,));t.start()
  try:
   reader.put(('simulator',RAW));wait_for(lambda:g.counts['acks']==1)
   assert bool(g.poll()['acks'])is not choose
   if choose:assert base64.b64decode(g.stream_acks()[0]['bytes'])==RAW
   else:
    with pytest.raises(ValueError):g.stream_acks()
   assert len(reader.threads)==1
   g.retire()
   with pytest.raises(ValueError):g.stream_acks()
  finally:stop.set();t.join(1)

@pytest.mark.parametrize('policy,transport',[(None,'ordered-websocket-v1'),('bad','ordered-websocket-v1'),(POLICY,None)])
def test_explicit_policy_requires_existing_stream(policy,transport,tmp_path):
 raw=json.loads((PROFILES/CLOUD).read_text());raw['operator_ack_return_policy']=policy
 if transport is None:raw.pop('operator_ordinary_transport_policy')
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='explicit_stream_ack_return_policy_required'):SimulationProfile.load(p)
 runtime,_=rig();runtime.profile.raw.update(raw)
 route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')))
 with pytest.raises(ValueError,match='explicit_stream_ack_return_policy_required'):BrowserActions(runtime,route)

def test_selected_profile_bootstrap_and_all_prior_limits_preserved():
 runtime,_=rig();runtime.profile=SimulationProfile.load(PROFILES/CLOUD)
 runtime.supervisor.initial_alignment_policy=runtime.profile.raw['initial_alignment_policy']
 route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')))
 b=BrowserActions(runtime,route).bootstrap
 assert b['ack_return_policy']==POLICY and b['ordinary_transport_policy']=='ordered-websocket-v1'
 assert b['stream_startup_timeout_ms']==350 and b['state_heartbeat_ns']=='25000000'
 runtime.profile=SimulationProfile.load(PROFILES/OLD)
 assert 'ack_return_policy'not in BrowserActions(runtime,route).bootstrap

def test_actual_node_client_receives_exact_owner_ack_through_real_server(monkeypatch,tmp_path):
 c=selected();made=capture(monkeypatch)
 with endpoint(monkeypatch,control=c)as state:
  c['endpoint'].ack_receiver.put(('simulator',RAW));wait_for(lambda:made[0].counts['acks']==1)
  for name in ('control-http.mjs','control-wire.mjs','latency-profile.mjs'):(tmp_path/name).write_bytes((ROOT/'operator/camera'/name).read_bytes())
  (tmp_path/'client-build.mjs').write_text('export const CLIENT_BUNDLE='+json.dumps(state['headers']['X-Teleop-Client-Bundle'])+';export const CLIENT_PROTOCOL='+json.dumps(state['headers']['X-Teleop-Client-Protocol'])+';')
  (tmp_path/'real.mjs').write_text("""import fs from 'node:fs';import {ControlHttp}from './control-http.mjs';
const v=JSON.parse(fs.readFileSync(0,'utf8'));globalThis.location={href:v.base};const acks=[],failures=[];
const http=new ControlHttp({ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',sessionEpoch:'native-session',onAck:(sender,raw)=>{acks.push([sender,Buffer.from(raw).toString('base64')]);return false;},onFailure:e=>failures.push(String(e)),streamFactory:url=>new WebSocket(url,{protocols:['teleop-control-v1'],headers:{Origin:'http://127.0.0.1:0'}}),fetcher:(path,options={})=>options.method?fetch(new URL(path,v.base),options):new Promise(()=>{})});
try{http.start();http.sendAction(Uint8Array.from(Buffer.from(v.packet.bytes,'base64')));const end=performance.now()+900;while(!acks.length&&performance.now()<end)await new Promise(r=>setTimeout(r,2));http.sendAction(Uint8Array.from(Buffer.from(v.stop.bytes,'base64')),true);while(http.snapshot().delivered<2&&performance.now()<end)await new Promise(r=>setTimeout(r,2));console.log(JSON.stringify({acks,failures,history:http.history}));if(acks.length!==1||acks[0][1]!==v.ack||failures.length||http.snapshot().delivered!==2)process.exitCode=1;}finally{http.close();}""")
  request=dict(base='http://%s:%s/'%state['address'],packet=packet('grip'),stop=packet('stop'),ack=base64.b64encode(RAW).decode())
  run=subprocess.run([os.environ['TELEOP_NODE'],str(tmp_path/'real.mjs')],input=json.dumps(request),text=True,capture_output=True,timeout=3)
  assert run.returncode==0,(run.stdout,run.stderr)
  result=json.loads(run.stdout);row=next(r for r in result['history']if r['kind']=='ack-receipt')
  assert row['path']=='/control-stream'and row['clientAdmitted']is False

@pytest.mark.parametrize('key',['X-Teleop-Client-Bundle','X-Teleop-Client-Protocol','X-Teleop-Session-Epoch','X-Teleop-Document-Epoch'])
def test_selected_stream_identity_refusal_does_not_consume_pending_ack(monkeypatch,key):
 c=selected();made=capture(monkeypatch)
 with endpoint(monkeypatch,control=c)as state:
  c['endpoint'].ack_receiver.put(('simulator',RAW));wait_for(lambda:made[0].counts['acks']==1)
  with stream(state)as ws:
   ws.send(json.dumps({'headers':{**state['headers'],key:'wrong'}}))
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)
  assert made[0].acks.qsize()==1

def test_selected_stream_single_slot_and_bad_request_order_preserve_ack(monkeypatch):
 from websockets.exceptions import InvalidStatus
 c=selected();made=capture(monkeypatch)
 with endpoint(monkeypatch,control=c)as state:
  c['endpoint'].ack_receiver.put(('simulator',RAW));wait_for(lambda:made[0].counts['acks']==1)
  with stream(state)as ws:
   auth(ws,state)
   with pytest.raises(InvalidStatus):
    with stream(state):pass
   offer(ws,2,[packet('grip')])
   with pytest.raises(ConnectionClosed):ws.recv(timeout=1)
  assert made[0].acks.qsize()==1 and c['endpoint'].action_sender.ordinary.empty()

def test_profile_delta_declares_ack_return_and_selected_genuine_cadence():
 import hashlib
 after=json.loads((PROFILES/CLOUD).read_text());assert after.pop('operator_ack_return_policy')==POLICY
 assert after['operator_state_heartbeat_ns']==25000000
 assert after.pop('operator_control_delivery_policy')=='owned_native_control_v1'
 assert after.pop('operator_intent_wire_policy')=='compact_original_history_v1'
 assert after.pop('operator_pending_body_bytes')==131072
 assert after.pop('y_hold_policy')=='owned_original_overlap_disable_hold_v1'
 assert after.pop('park_presentation_continuity_policy')=='captured_global_identity_original_freshness_v1'
 assert after.pop('park_presentation_deadline_policy')=='local_capture_original_action_bound_v1'
 after['operator_state_heartbeat_ns']=25000000
 assert after['operator_presentation_publication_policy']=='latest_presented_with_genuine_input_v1'
 after['operator_presentation_publication_policy']='changed_frame_immediate_v2'
 assert after['owner_work_budget_s']==.1 and after['owner_start_gap_s']==.1 and after['owner_work_p99_s']==.05
 assert after['owner_work_revision_sha256']=='db08d094a1e091320cc37be278220fbd2192478c85d88f3b36dddd571c7e690c'
 after.update(owner_work_budget_s=.065,owner_start_gap_s=.065,owner_work_revision_sha256='4437f3e3ab8facde824a332ac59421f28ea52a1847be9d1f1be688d7acaaac8f')
 # Pin every other value; the exact display publication delta is separately selected.
 assert hashlib.sha256(json.dumps(after,sort_keys=True,separators=(',',':')).encode()).hexdigest()=='8e4d7051e4d9788bb18e4643fba0fc6103a6999fc52fb01336e0bd018616b6dd'


def test_selected_receipt_only_request_returns_original_ack_without_native_input(monkeypatch):
 c=selected();made=capture(monkeypatch)
 with endpoint(monkeypatch,control=c)as state:
  c['endpoint'].ack_receiver.put(('simulator',RAW))
  wait_for(lambda:made[0].counts['acks']==1)
  def forbidden(*args,**kwargs):raise AssertionError('receipt_only_request_must_not_publish')
  monkeypatch.setattr(made[0],'send',forbidden)
  with stream(state)as ws:
   auth(ws,state);offer(ws,1,[]);reply=json.loads(ws.recv(timeout=1))
   assert reply==dict(request_id=1,offered=[],feedback=None,acks=[dict(sender='simulator',bytes=base64.b64encode(RAW).decode())])
  assert c['endpoint'].action_sender.ordinary.empty() and c['endpoint'].action_sender.priority.empty()

def test_legacy_stream_still_refuses_empty_control_batch(monkeypatch):
 c=setup_control()
 with endpoint(monkeypatch,control=c)as state:
  with stream(state)as ws:
   auth(ws,state);offer(ws,1,[])
   with pytest.raises(ConnectionClosed)as failure:ws.recv(timeout=1)
   assert 'bounded_control_batch_required' in failure.value.rcvd.reason
  assert c['endpoint'].action_sender.ordinary.empty()
