"""Actual private HTTP adapter, immutable cached frames and bounded wakeup."""
import concurrent.futures,hashlib,json,threading,urllib.request,urllib.error
from queue import Queue,Empty
from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import operator_view
from test_operator_view import EXPECTED,Report,Journal

class Frame:
 def __init__(self,number):self.number=number
 def packet(self):return b'exact-packet-'+str(self.number).encode()
 def metadata(self):return {'capture':{'model_hash':'model','mount_hash':'camera','reference':{'epoch':'epoch','frame_id':self.number,'profile_hash':'profile'},'source':{'clock_epoch':'robot','original_ns':str(self.number)}}}

@pytest.fixture
def adapter(monkeypatch):
 bound=Queue();frames=Queue();waits=Queue();report=Report();stop=threading.Event();ready=threading.Event()
 original_server=operator_view.ThreadingHTTPServer;original_condition=threading.Condition
 class Server(original_server):
  def __init__(self,address,handler):super().__init__(('127.0.0.1',0),handler);bound.put(self.server_address)
 class Condition(original_condition):
  def wait_for(self,predicate,timeout=None):
   if timeout==.04:waits.put(timeout)
   return super().wait_for(predicate,timeout)
 monkeypatch.setattr(operator_view,'ThreadingHTTPServer',Server)
 monkeypatch.setattr(operator_view.threading,'Condition',Condition)
 journals={k:Journal()for k in('encoding','deliveries')}
 thread=threading.Thread(target=operator_view._view_loop,args=(frames,{},EXPECTED,0,stop,ready,report),kwargs={'journals':journals});thread.start();address=bound.get(timeout=2);assert ready.wait(2)
 def fetch(headers=None,path='/frame'):
  request=urllib.request.Request(f'http://127.0.0.1:{address[1]}'+path,headers=headers or{})
  try:response=urllib.request.urlopen(request,timeout=2)
  except urllib.error.HTTPError as error:response=error
  with response:return response.status,response.read(),response.headers.get('ETag')
 yield frames,waits,fetch,stop,report,journals
 stop.set();thread.join(2);assert not thread.is_alive();assert report.value['handlers_closed']and report.value['reader_closed']


def test_exact40ms_new_frame_wake_and_original_delivery_evidence(adapter):
 frames,waits,fetch,stop,report,journals=adapter;frames.put(Frame(1))
 status,body,tag=fetch({'X-Teleop-Frame-Wait-Ms':'40'});assert status==200 and body==Frame(1).packet()
 assert tag==hashlib.sha256(body).hexdigest()
 with concurrent.futures.ThreadPoolExecutor(1)as pool:
  result=pool.submit(fetch,{'If-None-Match':tag,'X-Teleop-Frame-Wait-Ms':'40'})
  assert waits.get(timeout=1)==.04
  # First wait may have seen a ready frame. Drain that diagnostic explicitly.
  if not waits.empty():waits.get_nowait()
  frames.put(Frame(2));status,body,newtag=result.result(timeout=2)
 assert status==200 and body==Frame(2).packet()and newtag!=tag
 status,body,_=fetch({'If-None-Match':newtag,'X-Teleop-Frame-Wait-Ms':'40'});assert status==304 and body==b''
 assert waits.get(timeout=1)==.04


@pytest.mark.parametrize('value',['0','41','4000','40.0','-1','garbage'])
def test_wait_cannot_be_widened(adapter,value):
 assert adapter[2]({'X-Teleop-Frame-Wait-Ms':value})[0]==400


def test_idle_source_still_204_and_legacy_request_has_no_long_wait(adapter):
 frames,waits,fetch,*_=adapter
 assert fetch()[0]==204 and waits.empty()
 assert fetch({'X-Teleop-Frame-Wait-Ms':'40'})[0]==204 and waits.get(timeout=1)==.04


# Lifecycle retirement and live-dependency503 are exercised with explicit
# response/socket orderings in test_http_view_retirement.py.
