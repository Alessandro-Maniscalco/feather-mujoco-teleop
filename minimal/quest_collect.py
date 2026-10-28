"""Passive bounded CDP capture. No ADB, navigation, VR entry or controller input."""
import argparse, asyncio, gzip, json, os, shutil, signal, time
from pathlib import Path
from urllib.parse import urlsplit

HERE=Path(__file__).resolve().parent
MAX_BYTES=32*1024**2
RESERVE=8*1024**3+16*1024**2

class HealthMonitor:
    """Passive live fault status; never retries, acknowledges or enables control."""
    def __init__(self,directory):
        self.path=Path(directory)/'health.json';self.previous=None
    def observe(self,value,host_ns,*,unavailable=None):
        transport=value.get('transport') or {}
        ordinary=transport.get('ordinaryTransport') or {}
        reason=unavailable or (ordinary.get('reason') if ordinary.get('failed') else None)
        owner=value.get('owner') or {}
        hold=owner.get('phase')=='supported_hold' and owner.get('reason')
        recovery=owner.get('reason')=='collision_recovery_held_y' and owner.get('operator_enabled')is True
        label=value.get('label')
        status='unavailable' if unavailable else 'fault' if reason or label in ('Fault','Disconnected') else 'recovery' if recovery else 'hold' if hold else 'loading' if value.get('loading') else 'observing'
        if reason is None and (hold or recovery):reason=owner['reason']
        row=dict(kind='quest-health',host_observed_ns=str(host_ns),original_ns=value.get('original_ns'),
            status=status,label=label,reason=reason,enabled=(value.get('state')or{}).get('enabled'),
            frames=value.get('frames'),xr=value.get('xr'),owner=owner,automatic_enable=False)
        pending=self.path.with_suffix('.pending');pending.write_text(json.dumps(row,separators=(',',':'))+'\n');pending.replace(self.path)
        signature=(status,label,reason)
        if signature==self.previous:return None
        self.previous=signature
        print(json.dumps(row,separators=(',',':')),flush=True)
        return row

class Capture:
    """Concatenated gzip members retain complete JSON records under one global cap."""
    def __init__(self,directory,*,quota=MAX_BYTES,reserve=RESERVE):
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=False)
        self.quota,self.reserve=quota,reserve;self.bytes=self.records=self.dropped=0;self.reason=None
        self.file=(self.directory/"browser.jsonl.gz").open("xb")
    def offer(self,row):
        if self.reason:self.dropped+=1;return False
        raw=(json.dumps(row,separators=(",",":"))+"\n").encode()
        if len(raw)>8*1024**2:self.reason="record_size_limit";self.dropped+=1;return False
        data=gzip.compress(raw,compresslevel=1,mtime=0)
        if self.bytes+len(data)>self.quota or shutil.disk_usage(self.directory).free-len(data)<self.reserve:
            self.reason="optional_diagnostic_storage_limit";self.dropped+=1;return False
        try:self.file.write(data)
        except OSError as error:self.reason=type(error).__name__;self.dropped+=1;return False
        self.bytes+=len(data);self.records+=1;return True
    def close(self,reason):
        self.file.close()
        receipt=dict(schema="teleop-browser-capture-v1",termination_reason=reason,bytes=self.bytes,
            records=self.records,dropped=self.dropped,recording_error=self.reason,
            complete=self.dropped==0,quota_bytes=self.quota,min_free_bytes=self.reserve,
            clocks="All browser originals preserved; host_observed_ns is a separate monotonic clock.")
        (self.directory/"collector-result.json").write_text(json.dumps(receipt,indent=2)+"\n")
        return receipt

async def collect(a):
    from websockets.asyncio.client import connect
    u=urlsplit(a.websocket_url)
    if u.scheme!="ws" or u.hostname not in ("127.0.0.1","localhost") or not u.path.startswith("/devtools/page/"):
        raise ValueError("explicit_local_page_cdp_websocket_required")
    capture=Capture(a.output,quota=a.quota_bytes);health=HealthMonitor(a.output);reason="collector_deadline";sequence=0;serial=0;stop=asyncio.Event()
    loop=asyncio.get_running_loop()
    for sig in (signal.SIGTERM,signal.SIGINT):loop.add_signal_handler(sig,stop.set)
    try:
        async with connect(a.websocket_url,max_size=8*1024**2,max_queue=4,compression=None) as socket:
            async def evaluate(expression):
                nonlocal serial
                serial+=1;identity=serial
                await socket.send(json.dumps(dict(id=identity,method="Runtime.evaluate",params=dict(expression=expression,returnByValue=True,awaitPromise=True))))
                until=loop.time()+3
                while True:
                    response=json.loads(await asyncio.wait_for(socket.recv(),max(.001,until-loop.time())))
                    if response.get("id")==identity:
                        if "error"in response or response.get("result",{}).get("exceptionDetails"):raise RuntimeError("cdp_evaluation_failed")
                        return response["result"]["result"].get("value")
                    if loop.time()>=until:raise TimeoutError("cdp_evaluation_deadline")
            origin=await evaluate("location.origin")
            if origin not in ("http://localhost:17890","http://127.0.0.1:17890"):raise ValueError("exact_teleop_origin_required")
            await evaluate((HERE/"quest_input_observer.js").read_text())
            expression=(HERE/"quest_snapshot.js").read_text();deadline=time.monotonic()+a.seconds
            while not stop.is_set() and time.monotonic()<deadline:
                if a.owner_result and a.owner_result.exists():reason="owner_closed";break
                value=json.loads(await evaluate(expression));sequence+=1;observed=time.monotonic_ns()
                health.observe(value,observed)
                if not capture.offer(dict(sequence=sequence,host_observed_ns=str(observed),**value)):
                    reason="optional_recording_stopped";break
                try:await asyncio.wait_for(stop.wait(),.5)
                except TimeoutError:pass
            if stop.is_set():reason="collector_signal"
    except Exception as error:
        health.observe({},time.monotonic_ns(),unavailable=type(error).__name__)
        reason=type(error).__name__;capture.offer(dict(kind="collector_error",host_observed_ns=str(time.monotonic_ns()),error_type=reason))
    finally:
        health.observe({},time.monotonic_ns(),unavailable=reason)
        capture.close(reason)
        for sig in (signal.SIGTERM,signal.SIGINT):loop.remove_signal_handler(sig)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--websocket-url",required=True)
    p.add_argument("--output",type=Path,required=True);p.add_argument("--owner-result",type=Path)
    p.add_argument("--seconds",type=int,default=1800)
    p.add_argument("--quota-bytes",type=int,choices=(MAX_BYTES,4*MAX_BYTES),default=MAX_BYTES)
    a=p.parse_args()
    if not 1<=a.seconds<=1845:raise ValueError("finite_collector_1_to_1845_seconds")
    asyncio.run(collect(a))
if __name__=="__main__":main()
