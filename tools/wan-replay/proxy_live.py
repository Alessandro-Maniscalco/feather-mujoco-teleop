"""Attended-only measured-delay proxy; bounded metadata, no wire recording/admission."""
from pathlib import Path
import argparse,asyncio,collections,hashlib,json,queue,signal,threading,time,shutil
import measured_proxy as measured
class Journal:
 def __init__(self,out,c):
  self.out=out;self.error=None;self.closed=False;self.records=0;self.offset=0;self.dropped_metadata=0;self.q=queue.Queue(512);self.tail=collections.deque(maxlen=4096);self.counts=collections.Counter();self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
 def run(self):
  try:
   while True:
    row=self.q.get()
    if row is None:return
    self.tail.append(row);self.counts[row['kind']]+=1
  except BaseException as exc:self.error=repr(exc)
 def offer(self,row,payload=None):
  if self.closed:raise ValueError('diagnostic journal closed')
  row=dict(row,index=self.records,observed_ns=time.monotonic_ns());self.records+=1
  if payload is not None:row.update(bytes=len(payload),sha256=hashlib.sha256(payload).hexdigest(),payload_archived=False)
  try:self.q.put_nowait(row)
  except queue.Full:self.dropped_metadata+=1
 async def close(self):
  self.closed=True;await asyncio.to_thread(self.q.put,None,True,2);await asyncio.to_thread(self.thread.join,2)
  if self.thread.is_alive():raise RuntimeError('diagnostic drain timeout')
  (self.out/'events.jsonl').write_text(''.join(json.dumps(row,separators=(',',':'))+'\n' for row in self.tail))

class Bridge:
 def __init__(self):self.tasks=set();self.writers=set();self.server=None
 async def accept(self,reader,writer):
  task=asyncio.current_task();self.tasks.add(task);self.writers.add(writer);up=None;children=[]
  try:
   ur,up=await asyncio.wait_for(asyncio.open_connection('127.0.0.1',17891),2);self.writers.add(up)
   up.write(b'\x05\x01\x00');await up.drain()
   if await ur.readexactly(2)!=b'\x05\x00':raise RuntimeError('SOCKS greeting')
   up.write(b'\x05\x01\x00\x01\x7f\x00\x00\x01'+(17890).to_bytes(2,'big'));await up.drain()
   answer=await ur.readexactly(10)
   if answer[:4]!=b'\x05\x00\x00\x01':raise RuntimeError('SOCKS CONNECT')
   async def pipe(r,w):
    while True:
     data=await r.read(16384)
     if not data:
      if w.can_write_eof():w.write_eof();await w.drain()
      return
     w.write(data);await w.drain()
   children=[asyncio.create_task(pipe(reader,up)),asyncio.create_task(pipe(ur,writer))];await asyncio.gather(*children)
  except (OSError,asyncio.IncompleteReadError,asyncio.CancelledError):pass
  finally:
   for c in children:c.cancel()
   if children:await asyncio.gather(*children,return_exceptions=True)
   for w in (up,writer):
    if w is not None:
     w.close();self.writers.discard(w)
   self.tasks.discard(task)
 async def start(self):self.server=await asyncio.start_server(self.accept,'127.0.0.1',17892,limit=16384,backlog=16)
 async def close(self):
  self.server.close();await self.server.wait_closed()
  for w in list(self.writers):w.close()
  for t in list(self.tasks):t.cancel()
  if self.tasks:await asyncio.gather(*list(self.tasks),return_exceptions=True)

def snapshot(proxy):
 return {'schema':'quest-measured-replay-live-v1','observed_ns':time.monotonic_ns(),'origin_initialized':proxy.origin_initialized,'connections_started':proxy.next_id,'active_connections':len(proxy.tasks),'pending_bytes':proxy.pending,'max_pending_bytes':proxy.high_pending,'closed_connections':len(proxy.rows),'rejected_connections':proxy.rejected,'failure':proxy.failure,'metadata_records':proxy.journal.records,'metadata_dropped':proxy.journal.dropped_metadata,'event_counts':dict(proxy.journal.counts),'recent_events':list(proxy.journal.tail)[-12:],'raw_wire_archived':False,'qualified':False}

async def run(plan, output, self_test):
 base,samples,counts=measured.validate(plan)
 endpoint=plan['base']
 if (endpoint['listen_host'],endpoint['listen_port'],endpoint['upstream_host'],endpoint['upstream_port'])!=('127.0.0.1',17891,'127.0.0.1',17890):
  raise ValueError('replay requires loopback ports 17891 and 17890')
 if not self_test and shutil.disk_usage(output.parent).free<8*1024**3+16*1024**2:
  raise RuntimeError('preview disk reserve')
 output.mkdir(mode=0o700)
 plan_bytes=json.dumps(plan,indent=2).encode()+b'\n'
 (output/'replay-plan.json').write_bytes(plan_bytes)
 cls=measured.make_proxy(base);base.Journal=Journal
 out=output/('proxy-selftest' if self_test else 'proxy-live');proxy=cls(plan,out,samples,counts,hashlib.sha256(plan_bytes).hexdigest());proxy.c['max_total_connections']=65536;bridge=Bridge();echo=None
 if self_test:
  async def respond(r,w):
   try:
    while data:=await r.read(16384):w.write(data);await w.drain()
   finally:w.close()
  echo=await asyncio.start_server(respond,'127.0.0.1',17890)
 await proxy.start();await bridge.start()
 try:
  if self_test:
   r,w=await asyncio.open_connection('127.0.0.1',17892);data=b'quest-delay-route-check-'+bytes(range(256))*4;start=time.monotonic_ns();w.write(data);await w.drain();received=await asyncio.wait_for(r.readexactly(len(data)),3);elapsed=time.monotonic_ns()-start
   assert received==data and 178_000_000<=elapsed<2_000_000_000
   w.close();await w.wait_closed();result={'passed':True,'bytes_each_direction':len(data),'round_trip_ns':elapsed,'same_payload_sha256':hashlib.sha256(data).hexdigest(),'scope':'Actual TCP bridge/proxy byte preservation and bidirectional modeled delay; not teleop qualification'};(output/'proxy-selftest.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
  else:
   stop=asyncio.Event();loop=asyncio.get_running_loop()
   for sig in (signal.SIGINT,signal.SIGTERM):loop.add_signal_handler(sig,stop.set)
   deadline=time.monotonic()+1820
   (output/'route-ready.json').write_text(json.dumps({'bridge_port':17892,'socks_port':17891,'upstream_port':17890,'session_seconds':1800,'all_operator_stream_bytes_delayed':True,'qualified':False},indent=2)+'\n')
   while not stop.is_set() and not proxy.done.is_set() and time.monotonic()<deadline:
    row=snapshot(proxy);tmp=output/'network-latest.tmp';tmp.write_text(json.dumps(row,indent=2)+'\n');tmp.replace(output/'network-latest.json')
    if shutil.disk_usage(output).free<8*1024**3+16*1024**2:raise RuntimeError('preview disk reserve')
    try:await asyncio.wait_for(stop.wait(),2)
    except TimeoutError:pass
 finally:
  await bridge.close();result=await proxy.close('attended_session_end');result['diagnostic_scope']='Recent4096metadataevents only; no raw payload archive, no complete-record/qualification claim';result['metadata_dropped']=proxy.journal.dropped_metadata;(out/'ATTENDED_RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
  if echo is not None:echo.close();await echo.wait_closed()
def main():
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--plan',type=Path,required=True)
 parser.add_argument('--output',type=Path,required=True,help='new directory under an existing parent')
 parser.add_argument('--series-summary',type=Path,help='override the trace location while retaining its digest')
 parser.add_argument('--self-test',action='store_true',help='send an echo instead of attaching a simulator')
 args=parser.parse_args()
 plan=json.loads(args.plan.read_text())
 if args.series_summary is not None:plan['trace']['path']=str(args.series_summary.resolve())
 elif not Path(plan['trace']['path']).is_absolute():plan['trace']['path']=str((args.plan.parent/plan['trace']['path']).resolve())
 asyncio.run(run(plan,args.output.resolve(),args.self_test))

if __name__=='__main__':main()
