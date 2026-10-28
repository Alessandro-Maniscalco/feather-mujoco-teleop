"""Private loopback/fake-write controls: original packets, bounded latest state, shutdown."""
import http.client,struct,threading,time
from pathlib import Path
from types import SimpleNamespace
import pytest
from operator_frame_stream import serve,POLICY
from test_http_keepalive import control
from test_http_view_retirement import endpoint
from test_frame_long_poll import Frame

def pushed_control():
 c=control();c['bootstrap']['frame_transport_policy']=POLICY;return c

def read_packet(response):
 length=struct.unpack('!I',response.read(4))[0];assert 1<=length<=4194304
 return response.read(length)

def test_real_http_push_originals_one_request_auth_capacity_and_teardown(monkeypatch):
 c=pushed_control()
 with endpoint(monkeypatch,control=c)as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1);other=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('GET','/frame-stream',headers=state['headers']);r=conn.getresponse();assert r.status==200
   assert r.getheader('Transfer-Encoding')=='chunked'
   # An idle/potentially blocked media connection cannot occupy the priority lane.
   import json,base64
   fixture=json.loads((Path(__file__).resolve().parents[1]/'operator/camera/test/control-wire-fixtures.json').read_text())
   original=next(x['bytes_b64']for x in fixture if x['name']=='stop')
   other.request('POST','/priority',json.dumps([dict(kind='action',bytes=original)]),headers={**state['headers'],'Content-Type':'application/octet-stream'})
   reply=other.getresponse();assert reply.status==200 and json.loads(reply.read())==[True]
   assert c['endpoint'].action_sender.priority.get_nowait()==base64.b64decode(original)
   for n in(1,2,3):state['frames'].put(Frame(n));assert read_packet(r)==Frame(n).packet()
   other.request('GET','/frame-stream',headers=state['headers']);extra=other.getresponse();assert extra.status==503;extra.read()
   began=time.monotonic();state['stop'].set();state['thread'].join(1);assert not state['thread'].is_alive();assert time.monotonic()-began<1
  finally:conn.close();other.close()
  rows=state['journals']['deliveries'].rows
  assert state['report'].value['served']==3
  assert [x['original_ns']for x in rows]==['1','2','3'];assert all(x['completed']and x['transport']==POLICY for x in rows)

@pytest.mark.parametrize('policy,bad',[ (False,False),(True,True)])
def test_default_or_wrong_session_never_pushes_original(monkeypatch,policy,bad):
 with endpoint(monkeypatch,control=pushed_control()if policy else control())as state:
  c=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   headers=dict(state['headers']);
   if bad:headers['X-Teleop-Session-Epoch']='retired-session'
   c.request('GET','/frame-stream',headers=headers);r=c.getresponse();assert r.status==409;r.read();assert not state['journals']['deliveries'].rows
  finally:c.close()

def test_latest_replaces_unsent_middle_and_records_exact_originals():
 changed=threading.Condition();stop=threading.Event();blocked=threading.Event();release=threading.Event();rows=[];writes=[];settings=[]
 def value(n):return(str(n),bytes([n]),{'capture':{'reference':{'frame_id':n},'source':{'original_ns':str(n)}}})
 latest=[value(1)]
 class Writer:
  def write(self,raw):
   writes.append(raw)
   if len(writes)==1:blocked.set();assert release.wait(1)
  def flush(self):pass
 class Socket:
  def setsockopt(self,*a):settings.append(a)
  def settimeout(self,t):assert t==.25
 handler=SimpleNamespace(request=Socket(),wfile=Writer(),send_response=lambda *_:None,send_header=lambda *_:None,end_headers=lambda:None)
 def observe(row):
  rows.append(row)
  if len(rows)==2:stop.set()
 t=threading.Thread(target=serve,args=(handler,lambda:latest[0],changed,stop.is_set,lambda:True,observe));t.start();assert blocked.wait(1)
 with changed:latest[0]=value(2);latest[0]=value(3);changed.notify_all()
 release.set();t.join(1);assert not t.is_alive()
 assert [r['original_ns']for r in rows]==['1','3'];assert all(r['completed']for r in rows);assert settings
 assert [raw.split(b'\r\n')[1][4:]for raw in writes]==[b'\1',b'\3']

def test_failed_write_retains_unconfirmed_original_and_closes_without_backlog():
 rows=[];changed=threading.Condition()
 class Socket:
  def setsockopt(self,*a):pass
  def settimeout(self,t):pass
 class Writer:
  def write(self,raw):raise TimeoutError('slow original write')
  def flush(self):assert False
 h=SimpleNamespace(request=Socket(),wfile=Writer(),send_response=lambda *_:None,send_header=lambda *_:None,end_headers=lambda:None)
 original=('exact',b'original',{'capture':{'reference':{'frame_id':7},'source':{'original_ns':'19'}}})
 with pytest.raises(TimeoutError):serve(h,lambda:original,changed,lambda:False,lambda:True,rows.append)
 assert len(rows)==1 and rows[0]['original_ns']=='19'and rows[0]['packet_sha256']=='exact'and rows[0]['completed']is False


def test_real_frontend_fetch_parser_pushes_originals_without_per_frame_request(monkeypatch):
 import subprocess,json,os,shutil
 from pathlib import Path
 node=os.environ.get('TELEOP_NODE')or shutil.which('node')or 'node'
 module=(Path(__file__).resolve().parents[1]/'operator/camera/control-http.mjs').as_uri()
 script="""import {consumeFrameStream} from MODULE;
 const args=JSON.parse(process.argv[1]),response=await fetch(args.url,{headers:args.headers});
 if(response.status!==200)throw Error('push refused');let current=true;const out=[];
 await consumeFrameStream(response.body,p=>{out.push(Buffer.from(p).toString('base64'));if(out.length===6)current=false;},{current:()=>current});
 console.log(JSON.stringify(out));""".replace('MODULE',json.dumps(module))
 with endpoint(monkeypatch,control=pushed_control())as state:
  proc=subprocess.Popen([node,'--input-type=module','-e',script,json.dumps({'url':f"http://127.0.0.1:{state['address'][1]}/frame-stream",'headers':state['headers']})],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
  try:
   # Preserve each original while the independently running JS parser receives it.
   # This is private loopback packet continuity, not a WAN timing qualification.
   state['frames'].put(Frame(1))
   deadline=time.monotonic()+2
   while not state['journals']['deliveries'].rows:
    assert time.monotonic()<deadline,'frontend did not receive initial headers/frame';time.sleep(.005)
   for n in range(2,7):
    time.sleep(.075);state['frames'].put(Frame(n))
   stdout,stderr=proc.communicate(timeout=3);assert proc.returncode==0,stderr
   import base64
   assert json.loads(stdout)==[base64.b64encode(Frame(n).packet()).decode()for n in range(1,7)]
  finally:
   if proc.poll()is None:proc.kill();proc.communicate()
