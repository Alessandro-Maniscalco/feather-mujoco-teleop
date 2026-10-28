"""Private loopback HTTP component controls; no live owner or graphics."""
from pathlib import Path
import http.client,json,socket,threading,time,sys
from queue import Queue
import pytest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import operator_view as view
from test_http_view_retirement import endpoint
from teleop_v2.loopback import ActionSender
from teleop_v2.operator_link import OperatorEndpoint

def control():
 return dict(bootstrap=dict(clock_epoch='fixture',stamp=dict(session_epoch='native-session')),endpoint=OperatorEndpoint(Queue(),Queue(),Queue(),ActionSender(Queue(maxsize=32),Queue(maxsize=8),threading.Event(),threading.Event()),lambda raw:True,Queue()))

def test_successful_gets_reuse_exact_connection_and_keep_nodelay(monkeypatch):
 with endpoint(monkeypatch)as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('GET','/session');reply=conn.getresponse();assert reply.status==200 and reply.version==11;reply.read();first=conn.sock
   assert first is not None
   conn.request('GET','/frame');reply=conn.getresponse();assert reply.status==204;assert reply.read()==b'';assert conn.sock is first
   # The server socket uses StreamRequestHandler's qualified NODELAY switch.
   assert 'disable_nagle_algorithm=True' in Path(view.__file__).read_text()
  finally:conn.close()

def test20_ordered_actions_receipts_and_priority_stop_share_persistent_semantics(monkeypatch):
 c=control();fixture=json.loads((Path(__file__).resolve().parents[1]/'operator/camera/test/control-wire-fixtures.json').read_text())
 action=dict(kind='action',bytes=next(r['bytes_b64']for r in fixture if r['name']=='grip'));stop=dict(kind='action',bytes=next(r['bytes_b64']for r in fixture if r['name']=='stop'))
 with endpoint(monkeypatch,control=c)as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1);headers={**state['headers'],'Content-Type':'application/octet-stream'}
  try:
   conn.request('POST','/control',body=json.dumps([action]*20),headers=headers);r=conn.getresponse();assert r.status==200 and json.loads(r.read())==[True]*20;first=conn.sock
   conn.request('POST','/priority',body=json.dumps([stop]),headers=headers);r=conn.getresponse();assert r.status==200 and json.loads(r.read())==[True];assert conn.sock is first
   import base64
   assert [c['endpoint'].action_sender.ordinary.get_nowait()for _ in range(20)]==[base64.b64decode(action['bytes'])]*20
   assert c['endpoint'].action_sender.priority.get_nowait()==base64.b64decode(stop['bytes'])
  finally:conn.close()

@pytest.mark.parametrize('raw_request',[
 b'GET /session HTTP/1.1\r\nHost: localhost\r\nContent-Length: 1\r\n\r\nx',
 b'GET /session HTTP/1.1\r\nHost: localhost\r\nTransfer-Encoding: chunked\r\n\r\n0\r\n\r\n',
 b'POST /control HTTP/1.1\r\nHost: localhost\r\nContent-Length: 1\r\nContent-Length: 1\r\n\r\nx'])
def test_ambiguous_framing_closes_without_admitting_next_request(monkeypatch,raw_request):
 with endpoint(monkeypatch)as state:
  sock=socket.create_connection(state['address'],timeout=1)
  try:
   sock.sendall(raw_request+b'GET /session HTTP/1.1\r\nHost: localhost\r\n\r\n');raw=b''
   while True:
    part=sock.recv(4096)
    if not part:break
    raw+=part
   assert raw.count(b'HTTP/1.1')==1 and b'400' in raw and b'Connection: close' in raw
  finally:sock.close()

def test_authority_refusal_closes_unread_post_body_and_old_document_stays_fenced(monkeypatch):
 with endpoint(monkeypatch,control=control())as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('POST','/control',body='[]',headers={'Content-Type':'application/octet-stream'});r=conn.getresponse();assert r.status==409;assert r.getheader('Connection')=='close';r.read();assert conn.sock is None
  finally:conn.close()

def test_idle_persistent_connection_is_interrupted_by_owned_teardown(monkeypatch):
 conn=None
 with endpoint(monkeypatch)as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1);conn.request('GET','/session');r=conn.getresponse();r.read();assert conn.sock is not None
  began=time.monotonic();state['stop'].set();state['thread'].join(1);assert not state['thread'].is_alive() and time.monotonic()-began<.35
 try:assert conn.sock.recv(1)==b''
 finally:conn.close()


def test_actual_socket_has_nodelay_and_exact_two_second_timeout(monkeypatch):
 observed=[];original=view.BaseHTTPRequestHandler.setup
 def setup(self):
  original(self);observed.append((self.connection.getsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY),self.connection.gettimeout()))
 monkeypatch.setattr(view.BaseHTTPRequestHandler,'setup',setup)
 with endpoint(monkeypatch)as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:conn.request('GET','/session');r=conn.getresponse();r.read()
  finally:conn.close()
 assert observed==[(1,2.0)]

def test_eight_handler_cap_stays_bounded_and_reopens_after_one_connection_closes(monkeypatch):
 with endpoint(monkeypatch,control=control())as state:
  held=[]
  try:
   for _ in range(8):
    c=http.client.HTTPConnection(*state['address'],timeout=1);c.request('GET','/session');r=c.getresponse();assert r.status==200;r.read();held.append(c)
   ninth=http.client.HTTPConnection(*state['address'],timeout=1)
   try:
    ninth.request('GET','/session')
    with pytest.raises((http.client.RemoteDisconnected,ConnectionResetError)):ninth.getresponse()
   finally:ninth.close()
   held.pop().close()
   c=http.client.HTTPConnection(*state['address'],timeout=1)
   try:c.request('GET','/session');r=c.getresponse();assert r.status==200;r.read()
   finally:c.close()
  finally:
   for c in held:c.close()

def test_priority_request_can_publish_under_six_normal_browser_connections(monkeypatch):
 import concurrent.futures
 c=control();entered=threading.Event();resume=threading.Event()
 def blocked(raw):entered.set();assert resume.wait(.11);return True
 from dataclasses import replace
 c['endpoint']=replace(c['endpoint'],intent_sender=blocked)
 fixture=json.loads((Path(__file__).resolve().parents[1]/'operator/camera/test/control-wire-fixtures.json').read_text())
 pose=dict(kind='intent',bytes=next(r['bytes_b64']for r in fixture if r['name']=='intent'));stop=dict(kind='action',bytes=next(r['bytes_b64']for r in fixture if r['name']=='stop'))
 with endpoint(monkeypatch,control=c)as state:
  held=[];headers={**state['headers'],'Content-Type':'application/octet-stream'}
  try:
   for _ in range(5):
    h=http.client.HTTPConnection(*state['address'],timeout=1);h.request('GET','/session');r=h.getresponse();r.read();held.append(h)
   def normal():
    h=http.client.HTTPConnection(*state['address'],timeout=1)
    try:h.request('POST','/control',body=json.dumps([pose]),headers=headers);r=h.getresponse();return r.status,r.read()
    finally:h.close()
   with concurrent.futures.ThreadPoolExecutor(1)as pool:
    pending=pool.submit(normal);assert entered.wait(1);urgent=http.client.HTTPConnection(*state['address'],timeout=1)
    try:
     started=time.monotonic();urgent.request('POST','/priority',body=json.dumps([stop]),headers=headers);r=urgent.getresponse();assert r.status==200 and json.loads(r.read())==[True];assert time.monotonic()-started<.15
    finally:urgent.close();resume.set()
    assert pending.result(timeout=1)==(200,b'[true]')
  finally:
   resume.set()
   for h in held:h.close()


@pytest.mark.parametrize('length,status',[(32767,200),(32768,400)])
def test_exact_body_size_bound_and_content_length_completion(monkeypatch,length,status):
 with endpoint(monkeypatch,control=control())as state:
  fixture=json.loads((Path(__file__).resolve().parents[1]/'operator/camera/test/control-wire-fixtures.json').read_text())
  payload=json.dumps([dict(kind='intent',bytes=next(r['bytes_b64']for r in fixture if r['name']=='intent'))]);payload+=' '*(length-len(payload))
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('POST','/control',body=payload,headers={**state['headers'],'Content-Type':'application/octet-stream'});r=conn.getresponse();assert r.status==status;r.read()
   if status==400:assert conn.sock is None
  finally:conn.close()

@pytest.mark.parametrize('length',['-1','not-a-number'])
def test_invalid_content_length_refuses_and_closes(monkeypatch,length):
 with endpoint(monkeypatch,control=control())as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('POST','/control',body='',headers={**state['headers'],'Content-Type':'application/octet-stream','Content-Length':length});r=conn.getresponse();assert r.status==400 and r.getheader('Connection')=='close';r.read();assert conn.sock is None
  finally:conn.close()


def test_retired_gateway_cannot_publish_through_reused_connection(monkeypatch):
 import operator_gateway
 original=operator_gateway.OperatorGateway;made=[]
 class Gateway(original):
  def __init__(self,*args):super().__init__(*args);made.append(self)
 monkeypatch.setattr(operator_gateway,'OperatorGateway',Gateway)
 with endpoint(monkeypatch,control=control())as state:
  conn=http.client.HTTPConnection(*state['address'],timeout=1)
  try:
   conn.request('GET','/session');r=conn.getresponse();r.read();made[0].retire()
   conn.request('POST','/control',body='[]',headers={**state['headers'],'Content-Type':'application/octet-stream'});r=conn.getresponse();assert r.status==400 and r.getheader('Connection')=='close';r.read();assert conn.sock is None and made[0].counts['actions']==made[0].counts['intents']==0
  finally:conn.close()
