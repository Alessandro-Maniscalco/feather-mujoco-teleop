"""Bounded SOCKS5 loopback stream delay. No authority, timestamp rewriting or WAN claim."""
import argparse
from collections import deque
import asyncio
import hashlib
import json
from pathlib import Path
import queue
import signal
import socket
import threading
import time


def require(value,message):
    if not value:raise ValueError(message)


def sha(raw):return hashlib.sha256(raw).hexdigest()


def validate(c):
    require(set(c)==set(profile(0)),"exact configuration fields")
    require(c["schema"]=="owned-loopback-link-v1","schema")
    require(c["listen_host"]==c["upstream_host"]=="127.0.0.1","loopback-only")
    require(type(c["listen_port"]) is int and 0<=c["listen_port"]<=65535 and type(c["upstream_port"]) is int and 1<=c["upstream_port"]<=65535,"ports")
    require(c["listen_port"]!=c["upstream_port"],"no self proxy")
    require(type(c["added_rtt_ms"]) is int and c["added_rtt_ms"] in (0,40,80,120),"declared delay levels")
    for key,low,high in [("max_connections",1,16),("max_total_connections",1,16384),("chunk_bytes",1,16384),("queue_chunks",1,64),("queue_bytes",1,1048576),("global_queue_bytes",1,16777216),("evidence_queue_records",1,512),("evidence_bytes",1,268435456),("evidence_records",1,250000),("lifetime_s",1,150)]:
        require(type(c[key]) is int and low<=c[key]<=high,key)
    return c


def profile(rtt,upstream_port=17890,listen_port=17891):
    return dict(schema="owned-loopback-link-v1",listen_host="127.0.0.1",listen_port=listen_port,upstream_host="127.0.0.1",upstream_port=upstream_port,added_rtt_ms=rtt,max_connections=16,max_total_connections=16384,chunk_bytes=16384,queue_chunks=64,queue_bytes=1048576,global_queue_bytes=8388608,evidence_queue_records=512,evidence_bytes=268435456,evidence_records=250000,lifetime_s=150)


class Journal:
    def __init__(self,out,c):
        self.out=out;self.config=c;self.q=queue.Queue(c["evidence_queue_records"]);self.error=None;self.closed=False;self.records=0;self.offset=0;self.budget=0
        self.thread=threading.Thread(target=self.run,name="owned-link-evidence",daemon=True);self.thread.start()
    def run(self):
        try:
            with (self.out/"events.jsonl").open("xb") as log,(self.out/"wire.bin").open("xb") as wire:
                while True:
                    item=self.q.get()
                    if item is None:break
                    row,payload=item
                    if payload is not None:wire.write(payload)
                    log.write(json.dumps(row,separators=(",",":"),allow_nan=False).encode()+b"\n")
        except BaseException as error:self.error=repr(error)
    def offer(self,row,payload=None):
        require(not self.closed and self.error is None,"evidence writer unavailable")
        row=dict(row,index=self.records,observed_ns=time.monotonic_ns())
        if payload is not None:
            row.update(archive_offset=self.offset,bytes=len(payload),sha256=sha(payload))
        cost=len(json.dumps(row))+ (len(payload) if payload is not None else 0)
        require(self.records<self.config["evidence_records"] and self.budget+cost<=self.config["evidence_bytes"],"evidence bound")
        try:self.q.put_nowait((row,payload))
        except queue.Full:raise ValueError("evidence queue bound")
        self.records+=1;self.budget+=cost
        if payload is not None:self.offset+=len(payload)
    async def close(self):
        self.closed=True
        # Separate writer owns disk IO; close itself is bounded and never drops silently.
        deadline=time.monotonic()+2
        while self.thread.is_alive():
            try:self.q.put_nowait(None);break
            except queue.Full:
                if time.monotonic()>=deadline:raise ValueError("evidence drain deadline")
                await asyncio.sleep(.001)
        await asyncio.to_thread(self.thread.join,max(0,deadline-time.monotonic()))
        require(not self.thread.is_alive() and self.error is None,"evidence close failure")


class Capacity:
    """One credit covers a reserved read or queued/in-flight bytes until drain."""
    def __init__(self,c):
        self.c=c;self.bytes=0;self.high=0;self.waiters=deque();self.active={}
    def grant(self):
        # Skip a direction already at its bound; oldest eligible reader wins.
        for _ in range(len(self.waiters)):
            token=self.waiters.popleft();s=token['state'];n=token['bytes'];f=token['future']
            if f.cancelled():continue
            if (s.get('_credit_chunks',0)>=self.c['queue_chunks']or
                s.get('_credit_bytes',0)+n>self.c['queue_bytes']or
                self.bytes+n>self.c['global_queue_bytes']):
                self.waiters.append(token);continue
            s['_credit_bytes']=s.get('_credit_bytes',0)+n;s['_credit_chunks']=s.get('_credit_chunks',0)+1
            s['max_reserved_bytes']=max(s.get('max_reserved_bytes',0),s['_credit_bytes']);s['max_reserved_chunks']=max(s.get('max_reserved_chunks',0),s['_credit_chunks'])
            self.bytes+=n;self.high=max(self.high,self.bytes);self.active[id(token)]=token;f.set_result(None)
    async def acquire(self,s):
        n=min(self.c['chunk_bytes'],self.c['queue_bytes'],self.c['global_queue_bytes'])
        token=dict(state=s,bytes=n,future=asyncio.get_running_loop().create_future());self.waiters.append(token);self.grant()
        try:await token['future'];return token
        except BaseException:
            if id(token)in self.active:self.release(token)
            else:
                self.waiters=deque(t for t in self.waiters if t is not token);self.grant()
            raise
    def resize(self,token,n):
        require(self.active.get(id(token))is token and 0<n<=token['bytes'],'exact read reservation')
        unused=token['bytes']-n;token['bytes']=n;token['state']['_credit_bytes']-=unused;self.bytes-=unused;self.grant()
    def release(self,token):
        require(self.active.pop(id(token),None)is token,'exact one credit release')
        s=token['state'];s['_credit_bytes']-=token['bytes'];s['_credit_chunks']-=1;self.bytes-=token['bytes'];self.grant()
    def release_stream(self,s):
        for token in list(self.active.values()):
            if token['state']is s:self.release(token)
        require(s.get('_credit_bytes',0)==s.get('_credit_chunks',0)==0,'complete stream credits')
        s.pop('_credit_bytes',None);s.pop('_credit_chunks',None)


class Proxy:
    def __init__(self,c,out):
        self.c=validate(dict(c));self.out=Path(out);self.out.mkdir(exist_ok=False)
        self.capacity=Capacity(c);self.journal=Journal(self.out,c);self.server=None;self.tasks=set();self.finishing=set();self.writers=set();self.done=asyncio.Event();self.failure=None;self.next_id=0;self.pending=0;self.high_pending=0;self.rejected=0;self.rows=[];self.closing=False;self.socket_close_timeouts=0
    def note(self,row,payload=None):
        try:self.journal.offer(row,payload)
        except BaseException as error:
            self.failure=repr(error);self.done.set();raise
    async def start(self):
        try:
            self.server=await asyncio.start_server(self.accept,self.c["listen_host"],self.c["listen_port"],limit=self.c["chunk_bytes"],backlog=self.c["max_connections"])
            self.port=self.server.sockets[0].getsockname()[1]
            ready=dict(schema="owned-link-ready-v1",listen_host=self.c["listen_host"],listen_port=self.port,upstream_host=self.c["upstream_host"],upstream_port=self.c["upstream_port"],configured_added_rtt_ms=self.c["added_rtt_ms"],application_one_way_delay_ns=self.c["added_rtt_ms"]*500000,scope="SOCKS CONNECT setup is local; every subsequent stream byte, including HTTP static/startup traffic, is delayed. Native internal LiveKit remains local. TCP packets/handshakes are not WAN emulation.")
            (self.out/"ready.json").write_text(json.dumps(ready,indent=2)+"\n")
            return ready
        except BaseException:
            await self.journal.close();raise
    async def accept(self,reader,writer):
        if self.closing or len(self.tasks)>=self.c["max_connections"] or self.next_id>=self.c["max_total_connections"]:
            self.rejected+=1;writer.close();await writer.wait_closed();return
        task=asyncio.current_task();self.tasks.add(task);self.writers.add(writer);self.next_id+=1;cid=self.next_id;up=None;children=[]
        stats=dict(connection=cid,opened_ns=time.monotonic_ns(),error=None,streams={})
        try:
            await asyncio.wait_for(self.handshake(reader,writer),2)
            ur,up=await asyncio.wait_for(asyncio.open_connection(self.c["upstream_host"],self.c["upstream_port"],limit=self.c["chunk_bytes"]),2)
            self.writers.add(up)
            writer.write(b"\x05\x00\x00\x01\x7f\x00\x00\x01"+self.c["upstream_port"].to_bytes(2,"big"));await writer.drain()
            self.note(dict(kind="connected",connection=cid))
            for name,source,target in (("operator_to_robot",reader,up),("robot_to_operator",ur,writer)):
                target.transport.set_write_buffer_limits(high=self.c["chunk_bytes"],low=self.c["chunk_bytes"]//2)
                q=asyncio.Queue(self.c["queue_chunks"])
                state=dict(received_bytes=0,write_completed_bytes=0,pending_bytes=0,max_pending_bytes=0,max_pending_chunks=0,max_transport_buffer_bytes=0,max_scheduling_lateness_ns=0,rx=hashlib.sha256(),tx=hashlib.sha256())
                stats["streams"][name]=state
                children.extend([asyncio.create_task(self.receive(cid,name,source,q,state)),asyncio.create_task(self.send(cid,name,target,q,state))])
            await asyncio.gather(*children)
        except asyncio.CancelledError:stats["error"]="owned_cancel"
        except BaseException as error:
            stats["error"]=type(error).__name__+":"+str(error)
            if isinstance(error,ValueError) and any(s in str(error) for s in ("queue bound","evidence")):
                self.failure=stats["error"];self.done.set()
        finally:
            self.finishing.add(task)
            for child in children:child.cancel()
            if children:await asyncio.gather(*children,return_exceptions=True)
            for channel in (up,writer):
                if channel is not None:
                    channel.close()
                    try:await asyncio.wait_for(channel.wait_closed(),.2)
                    except TimeoutError:self.socket_close_timeouts+=1
                    except OSError:pass
                    self.writers.discard(channel)
            for state in stats["streams"].values():
                self.capacity.release_stream(state)
                self.pending-=state["pending_bytes"]
                state["not_confirmed_write_bytes"]=state["received_bytes"]-state["write_completed_bytes"]
                state["received_sha256"]=state.pop("rx").hexdigest();state["write_completed_sha256"]=state.pop("tx").hexdigest()
            stats["closed_ns"]=time.monotonic_ns();self.rows.append(stats)
            try:self.note(dict(kind="closed",**stats))
            except ValueError:pass
            self.tasks.discard(task);self.finishing.discard(task)
    async def handshake(self,r,w):
        version,n=await r.readexactly(2);require(version==5 and 1<=n<=8,"SOCKS greeting")
        methods=await r.readexactly(n);require(0 in methods,"SOCKS noauth unavailable")
        w.write(b"\x05\x00");await w.drain()
        version,command,reserved,kind=await r.readexactly(4)
        require((version,command,reserved)==(5,1,0),"CONNECT only")
        if kind==1:host=socket.inet_ntoa(await r.readexactly(4))
        elif kind==3:
            n=(await r.readexactly(1))[0];require(1<=n<=9,"bounded loopback hostname")
            host=(await r.readexactly(n)).decode("ascii")
        else:raise ValueError("IPv4 loopback target only")
        port=int.from_bytes(await r.readexactly(2),"big")
        require(host in ("127.0.0.1","localhost") and port==self.c["upstream_port"],"owned target allowlist")
    async def receive(self,cid,name,r,q,s):
        while True:
            token=await self.capacity.acquire(s)
            try:data=await r.read(token['bytes'])
            except BaseException:self.capacity.release(token);raise
            if not data:
                self.capacity.release(token);await q.put(None);return
            stamp=time.monotonic_ns();offset=s["received_bytes"];self.capacity.resize(token,len(data))
            s["received_bytes"]+=len(data);s["rx"].update(data)
            s["pending_bytes"]+=len(data);self.pending+=len(data)
            s["max_pending_bytes"]=max(s["max_pending_bytes"],s["pending_bytes"]);self.high_pending=max(self.high_pending,self.pending)
            s["max_pending_chunks"]=max(s["max_pending_chunks"],s['_credit_chunks'])
            due=stamp+self.c["added_rtt_ms"]*500000
            self.note(dict(kind="receive",connection=cid,direction=name,stream_offset=offset,received_ns=stamp,scheduled_ns=due,pending_bytes=s["pending_bytes"],global_pending_bytes=self.pending),data)
            q.put_nowait((data,stamp,due,offset,token))
            # Fair scheduling only, with no timed chunk/bandwidth delay.
            await asyncio.sleep(0)
    async def send(self,cid,name,w,q,s):
        while True:
            item=await q.get()
            if item is None:
                if w.can_write_eof():w.write_eof();await w.drain()
                return
            data,received,due,offset,token=item
            await asyncio.sleep(max(0,(due-time.monotonic_ns())/1e9))
            began=time.monotonic_ns()
            self.note(dict(kind="write_begin",connection=cid,direction=name,stream_offset=offset,bytes=len(data),sha256=sha(data),received_ns=received,scheduled_ns=due,write_started_ns=began))
            w.write(data);s["max_transport_buffer_bytes"]=max(s["max_transport_buffer_bytes"],w.transport.get_write_buffer_size());await w.drain()
            ended=time.monotonic_ns();s["tx"].update(data);s["write_completed_bytes"]+=len(data)
            s["pending_bytes"]-=len(data);self.pending-=len(data);self.capacity.release(token)
            s["max_scheduling_lateness_ns"]=max(s["max_scheduling_lateness_ns"],began-due)
            self.note(dict(kind="write_complete",connection=cid,direction=name,stream_offset=offset,bytes=len(data),sha256=sha(data),received_ns=received,scheduled_ns=due,write_started_ns=began,write_completed_ns=ended,pending_bytes=s["pending_bytes"],transport_buffer_bytes=w.transport.get_write_buffer_size()))
    async def close(self,reason="requested"):
        self.closing=True
        if self.server is not None:self.server.close()
        for writer in tuple(self.writers):writer.close()
        for task in tuple(self.tasks):
            if task not in self.finishing:task.cancel()
        if self.tasks:
            _,pending=await asyncio.wait(tuple(self.tasks),timeout=.75)
            if pending:self.failure="owned connection cleanup deadline"
        if self.server is not None:await asyncio.wait_for(self.server.wait_closed(),.5)
        evidence_error=None
        try:await self.journal.close()
        except BaseException as error:evidence_error=repr(error)
        report=dict(schema="owned-loopback-link-result-v1",configuration=self.c,reason=reason,failure=self.failure,evidence_error=evidence_error,connections=self.rows,rejected_connections=self.rejected,max_global_pending_bytes=self.high_pending,remaining_tasks=len(self.tasks),remaining_pending_bytes=self.pending,remaining_reserved_bytes=self.capacity.bytes,remaining_credit_tokens=len(self.capacity.active),remaining_credit_waiters=len(self.capacity.waiters),max_global_reserved_bytes=self.capacity.high,evidence_records=self.journal.records,archived_bytes=self.journal.offset,evidence_writer_closed=not self.journal.thread.is_alive(),socket_close_timeouts=self.socket_close_timeouts,cleanup_complete=not self.tasks and self.pending==0 and self.capacity.bytes==0 and not self.capacity.active and not self.capacity.waiters and not self.journal.thread.is_alive() and self.socket_close_timeouts==0,admission=False,qualified=False,scope="write_complete means local transport drain, not remote application receipt; aborted bytes are delivery unknown, never silently delivered/dropped. No TCP packet, geographic RTT, clock synchronization or teleop qualification claim.")
        for name in ("events.jsonl","wire.bin"):
            p=self.out/name
            if p.is_file():report[name+"_sha256"]=sha(p.read_bytes())
        samples={}
        if evidence_error is None:
            for line in (self.out/"events.jsonl").read_text().splitlines():
                row=json.loads(line)
                if row["kind"]=="write_complete":
                    values=samples.setdefault(row["direction"],dict(read_to_write_ns=[],scheduling_lateness_ns=[],drain_ns=[]))
                    values["read_to_write_ns"].append(row["write_started_ns"]-row["received_ns"])
                    values["scheduling_lateness_ns"].append(row["write_started_ns"]-row["scheduled_ns"])
                    values["drain_ns"].append(row["write_completed_ns"]-row["write_started_ns"])
        def distribution(rows):
            rows=sorted(rows);n=len(rows)
            return dict(count=n,minimum=rows[0],p50=rows[(n-1)//2],p95=rows[min(n-1,(95*n+99)//100-1)],p99=rows[min(n-1,(99*n+99)//100-1)],maximum=rows[-1])
        report["observed_chunk_timing"]={direction:{name:distribution(rows) for name,rows in values.items()} for direction,values in samples.items()}
        with (self.out/"RESULT.json").open("x") as f:json.dump(report,f,indent=2);f.write("\n")
        return report


async def serve(c,out):
    p=Proxy(c,out);await p.start()
    loop=asyncio.get_running_loop()
    for sig in (signal.SIGTERM,signal.SIGINT):loop.add_signal_handler(sig,p.done.set)
    reason="requested"
    try:await asyncio.wait_for(p.done.wait(),c["lifetime_s"])
    except TimeoutError:reason="finite_lifetime"
    finally:result=await p.close(reason)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--plan",required=True);p.add_argument("--plan-sha256",required=True);p.add_argument("--output",required=True);a=p.parse_args()
    raw=Path(a.plan).read_bytes();require(sha(raw)==a.plan_sha256,"exact link plan")
    c=json.loads(raw);result=asyncio.run(serve(validate(c),a.output))
    print(json.dumps(dict(cleanup_complete=result["cleanup_complete"],failure=result["failure"],qualified=False)))
    return int(not result["cleanup_complete"] or result["failure"] is not None or result["evidence_error"] is not None)


if __name__=="__main__":raise SystemExit(main())
