"""Exact compact/legacy native reconstruction and real client/gateway composition."""
import base64,json,os,subprocess,threading
from pathlib import Path
from dataclasses import replace
from queue import Queue
import pytest
from test_ingress_history import setup
from test_operator_gateway import module
from teleop_v2.operator_link import OperatorEndpoint
from teleop_v2.intent_window import POLICY,encode,decode
from teleop_v2.transport import ParsedIntent,encode_intent
from teleop_v2.model import SimulationProfile
ROOT=Path(__file__).resolve().parents[1]
COMPACT='compact_original_history_v1'
CLOUD=ROOT/'profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json'
def originals():return setup()[4][-3:]
def packet(rows):return dict(kind='intent',encoding=COMPACT,history=[base64.b64encode(p.raw).decode()for p in rows])
def gateway(selected=True):
 offered=[];peer=OperatorEndpoint(Queue(),Queue(),Queue(),lambda raw:True,lambda raw:offered.append(raw)or True,Queue())
 b=dict(clock_epoch='xr',intent_window_policy=POLICY)
 if selected:b.update(intent_wire_policy=COMPACT,ordinary_transport_policy='ordered-websocket-v1',frame_transport_policy='latest-packet-push-v1')
 return module.OperatorGateway(dict(bootstrap=b,endpoint=peer)),offered
@pytest.mark.parametrize('n',[1,2,3])
def test_compact_and_legacy_reconstruct_identical_native_original_window(n):
 rows=originals()[-n:];p=packet(rows);g,offered=gateway();stop=threading.Event();t=threading.Thread(target=g.run,args=(stop,));t.start()
 try:
  for wire in [p,dict(kind='intent',bytes=p['history'][-1],history=p['history'])]:
   assert g.send([wire])==[True];assert offered[-1]==encode(tuple(rows));assert [r.raw for r in decode(offered[-1])]==[r.raw for r in rows]
  assert len(json.dumps(p))<len(json.dumps(dict(kind='intent',bytes=p['history'][-1],history=p['history'])))
 finally:stop.set();t.join(1);assert not t.is_alive()
@pytest.mark.parametrize('fault',['empty','four','reorder','duplicate','identity','span','malformed','oversize','base64','extra','mixed','encoding','action','missing','unselected','priority'])
def test_invalid_compact_is_rejected_before_any_native_publication(fault):
 rows=originals();p=packet(rows);g,offered=gateway()
 if fault=='empty':p['history']=[]
 elif fault=='four':p['history']*=2
 elif fault=='reorder':p['history'].reverse()
 elif fault=='duplicate':p['history'][0]=p['history'][1]
 elif fault in ('identity','span'):
  changes={'session_epoch':'other'}if fault=='identity'else{'source_time_ns':rows[-1].wire.source_time_ns-100000001}
  p['history'][0]=base64.b64encode(encode_intent(replace(rows[0].wire,**changes))).decode()
 elif fault=='malformed':p['history'][0]=base64.b64encode(b'{}').decode()
 elif fault=='oversize':p['history'][0]=base64.b64encode(b'x'*1201).decode()
 elif fault=='base64':p['history'][0]='!!!'
 elif fault=='extra':p['unexpected']=True
 elif fault=='mixed':p['bytes']=p['history'][-1]
 elif fault=='encoding':p['encoding']='unknown'
 elif fault=='action':p['kind']='action'
 elif fault=='missing':p.pop('history')
 elif fault=='unselected':g.bootstrap.pop('intent_wire_policy')
 with pytest.raises((ValueError,TypeError)):g.send([p],priority=fault=='priority')
 assert not offered and g.outgoing.empty()and g.priority.empty()
@pytest.mark.parametrize('field,value',[('operator_intent_wire_policy','unknown'),('operator_intent_wire_policy',True),('operator_pose_history_policy',None),('operator_ordinary_transport_policy',None),('operator_frame_transport_policy',None)])
def test_profile_requires_explicit_cloud_window_dependencies(tmp_path,field,value):
 raw=json.loads(CLOUD.read_text());raw[field]=value;p=tmp_path/'p.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)
def test_real_bootstrap_selects_only_cloud_and_preserves_original_limits(monkeypatch):
 from test_cloud_state25_profile import NS,Supervisor,ActionDispatcher,BrowserActions
 profile=SimulationProfile.load(CLOUD);s=Supervisor(robot_id='sim',config_hash='c',model_hash='m',source_clock_epoch='xr',plant_clock_epoch='p',resolve_capture=lambda _:None,require_enable=True,initial_alignment_policy=profile.raw['initial_alignment_policy']);assert s.connect('operator','s',1000000000,authenticated=True)
 runtime=NS(profile=profile,supervisor=s,body_control_api='teleop-body-v1',configuration=NS(arm_control_policy='ik_position_v1',controls=NS(binding='direct-stick-robot-relative-v1')),dispatcher=lambda selection:ActionDispatcher(s,select=selection))
 b=BrowserActions(runtime,NS(render=NS(profile=NS(identity='camera')))).bootstrap
 assert b['intent_wire_policy']==COMPACT and b['intent_window_policy']==POLICY and not s.operator_enabled
 for p in (ROOT/'profiles').glob('*.json'):
  if p!=CLOUD:assert 'operator_intent_wire_policy'not in json.loads(p.read_text())
 assert profile.raw['max_pursuit_s']==.2 and profile.raw['max_feedback_age_s']==.25 and profile.raw['max_video_age_s']==.5

def test_real_node_client_to_real_gateway_preserves_every_original(tmp_path):
 rows=originals();script=tmp_path/'compose.mjs'
 script.write_text("""import {ControlHttp}from '"""+(ROOT/'operator/camera/control-http.mjs').as_uri()+"""';
import fs from 'node:fs';const originals=JSON.parse(fs.readFileSync(0,'utf8'));let ws;const h=new ControlHttp({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',intentWirePolicy:'compact_original_history_v1',streamFactory:()=>ws={bufferedAmount:0,send(body){const p=JSON.parse(body);if(p.packets){console.log(JSON.stringify(p.packets));queueMicrotask(()=>ws.onmessage({data:JSON.stringify({request_id:p.request_id,offered:p.packets.map(()=>true)})}));}},close(){}},fetcher:()=>new Promise(()=>{})});
for(const x of originals)h.sendIntent(Uint8Array.from(Buffer.from(x,'base64')));h.start();ws.onopen();ws.onmessage({data:'{\"ready\":true}'});for(let n=0;n<50;n++)await Promise.resolve();h.close();""")
 run=subprocess.run([os.environ['TELEOP_NODE'],str(script)],input=json.dumps(packet(rows)['history']),text=True,capture_output=True,timeout=3)
 assert run.returncode==0,(run.stdout,run.stderr);wire=json.loads(run.stdout);assert wire==[packet(rows)]
 g,offered=gateway();stop=threading.Event();t=threading.Thread(target=g.run,args=(stop,));t.start()
 try:assert g.send(wire)==[True];assert offered==[encode(tuple(rows))]
 finally:stop.set();t.join(1)


@pytest.mark.parametrize('field,value',[('robot_id','other'),('participant_id','other'),('channel','right'),('session_epoch','other'),('grab_generation',99),('stop_generation',99),('config_hash','other'),('model_hash','other'),('scene_revision',99),('calibration_revision',99),('clock_epoch','other'),('frame_epoch','other'),('profile_hash','other')])
def test_each_strict_native_identity_field_is_checked_in_compact_history(field,value):
 rows=originals();rows[0]=ParsedIntent(encode_intent(replace(rows[0].wire,**{field:value})));g,offered=gateway()
 with pytest.raises(ValueError,match='original_window_identity_or_order'):g.send([packet(rows)])
 assert not offered and g.outgoing.empty()

def test_actual_node_compact_stream_reaches_real_handler_and_strict_native_sender(monkeypatch,tmp_path):
 from test_operator_control_stream import setup_control
 from test_http_view_retirement import endpoint
 from teleop_v2.loopback import IntentSender
 rows=originals();c=setup_control();c['bootstrap'].update(intent_wire_policy=COMPACT,intent_window_policy=POLICY,frame_transport_policy='latest-packet-push-v1');left,right=Queue(),Queue()
 c['endpoint']=replace(c['endpoint'],intent_sender=IntentSender(left,right,threading.Event(),None,True))
 with endpoint(monkeypatch,control=c)as state:
  for name in ('control-http.mjs','control-wire.mjs','latency-profile.mjs'):(tmp_path/name).write_bytes((ROOT/'operator/camera'/name).read_bytes())
  (tmp_path/'client-build.mjs').write_text('export const CLIENT_BUNDLE='+json.dumps(state['headers']['X-Teleop-Client-Bundle'])+';export const CLIENT_PROTOCOL='+json.dumps(state['headers']['X-Teleop-Client-Protocol'])+';')
  script=tmp_path/'actual.mjs';script.write_text("""import fs from 'node:fs';import{ControlHttp}from './control-http.mjs';
const v=JSON.parse(fs.readFileSync(0,'utf8'));globalThis.location={href:v.base};const errors=[];
const h=new ControlHttp({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',intentWirePolicy:'compact_original_history_v1',sessionEpoch:'native-session',streamFactory:url=>new WebSocket(url,{protocols:['teleop-control-v1'],headers:{Origin:'http://127.0.0.1:0'}}),fetcher:()=>new Promise(()=>{}),onFailure:e=>errors.push(String(e))});
try{for(const x of v.originals)h.sendIntent(Uint8Array.from(Buffer.from(x,'base64')));h.start();const end=performance.now()+900;while(h.snapshot().delivered<1&&!errors.length&&performance.now()<end)await new Promise(r=>setTimeout(r,2));console.log(JSON.stringify({snapshot:h.snapshot(),history:h.history,errors}));if(h.snapshot().delivered!==1||errors.length)process.exitCode=1;}finally{h.close();}""")
  run=subprocess.run([os.environ['TELEOP_NODE'],str(script)],input=json.dumps(dict(base='http://%s:%s/'%state['address'],originals=packet(rows)['history'])),text=True,capture_output=True,timeout=3)
  assert run.returncode==0,(run.stdout,run.stderr);result=json.loads(run.stdout)
  offer=next(r['packet']for r in result['history']if r['kind']=='offer-receipt');assert offer==packet(rows)
  raw=left.get(timeout=1);assert raw==encode(tuple(rows));assert [p.raw for p in decode(raw)]==[p.raw for p in rows];assert right.empty()
