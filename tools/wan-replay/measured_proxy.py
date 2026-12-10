"""Private, finite application-stream replay over the reviewed loopback SOCKS proxy.

This is an experiment, not a packet emulator or qualification verdict.
"""
import argparse
import bisect
import asyncio
import hashlib
import importlib.util
import json
import re
from decimal import Decimal
from pathlib import Path
import socket
import shutil
import time
import corpus

BASE = Path(__file__).resolve().parents[2] / 'minimal/route_helpers/bounded_link_proxy_v1.py'
BASE_SHA256 = 'adc8f8ef4fe07d0dc35ad6aedcb8051836b6e77aff9fd14e0e76009c6ccaf170'
DIRECTIONS = ('operator_to_robot', 'robot_to_operator')

def require(condition, message):
    if not condition:
        raise ValueError(message)

def digest(data):
    return hashlib.sha256(data).hexdigest()

def integer(value, low, high, label):
    require(type(value) is int and low <= value <= high, label)
    return value

def load_base():
    require(digest(BASE.read_bytes()) == BASE_SHA256, 'reviewed proxy digest mismatch')
    spec = importlib.util.spec_from_file_location('reviewed_bounded_link_proxy', BASE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

def trace_samples(raw):
    """Extract RTTs by exact seq join; timeout is unknown, never a loss model."""
    require(len(raw) <= 16 * 1024 * 1024, 'trace size')
    events = [json.loads(line) for line in raw.splitlines() if line.strip()]
    require(len(events) <= 200000, 'trace record bound')
    require(len(events) >= 3 and events[0].get('event') == 'header' and
            events[0].get('version') == 1 and events[0].get('role') == 'client' and
            events[-1].get('event') == 'end', 'complete controlled client trace')
    finished = [row for row in events if row.get('event') == 'client_finished']
    require(len(finished) == 1 and finished[0].get('pending') == 0, 'client did not finish cleanly')
    sent, received, timed_out = {}, {}, set()
    for row in events:
        require(isinstance(row, dict), 'trace record')
        kind = row.get('event')
        if kind not in ('probe_send', 'probe_receive', 'probe_timeout'):
            continue
        seq = integer(row.get('seq'), 0, 2**63-1, 'trace seq')
        if kind == 'probe_send':
            stamp = integer(row.get('sent_ns'), 0, 2**63-1, 'original send timestamp')
            require(seq not in sent, 'duplicate send')
            sent[seq] = stamp
        elif kind == 'probe_receive':
            stamp = integer(row.get('received_ns'), 0, 2**63-1, 'original receive timestamp')
            require(seq not in received and seq not in timed_out, 'duplicate terminal')
            received[seq] = stamp
        else:
            require(seq not in received and seq not in timed_out, 'duplicate terminal')
            timed_out.add(seq)
    require(sent and set(sent) == set(received) | timed_out, 'complete send/terminal join')
    require(received, 'trace has no successful RTT')
    origin = min(sent.values())
    samples = []
    for seq, stamp in sorted(sent.items(), key=lambda pair: (pair[1], pair[0])):
        if seq in received:
            rtt = received[seq] - stamp
            require(0 <= rtt <= 60_000_000_000, 'nonnegative bounded RTT')
            samples.append((stamp-origin, rtt, seq))
    require(len({v[0] for v in samples}) == len(samples), 'distinct send timestamps')
    return samples, {'sends':len(sent), 'receives':len(received), 'timeouts':len(timed_out),
                     'late_or_duplicate':sum(row.get('event') == 'probe_late_or_duplicate' for row in events),
                     'skipped_records':sum(row.get('event') == 'probe_skipped' for row in events),
                     'run_id':events[0].get('run_id'), 'mbps':events[0].get('mbps')}

def public_samples(raw, trace):
    """Read one provider probe; its send cadence is explicitly assumed."""
    require(len(raw)<=16*1024*1024, 'trace size')
    data=json.loads(raw)
    index=integer(trace['probe_index'],0,1023,'probe index')
    cadence=integer(trace['assumed_cadence_ns'],1,60_000_000_000,'assumed cadence')
    results=data['results'];require(index<len(results),'probe index unavailable')
    item=results[index];result=item['result'];stats=result['stats']
    require(result['status']=='finished', 'unfinished public measurement')
    protocol=data.get('measurementOptions',{}).get('protocol','ICMP')
    expected='TCP' if trace.get('source','globalping-public-icmp-v1')=='globalping-public-tcp-v1' else 'ICMP'
    require(protocol==expected,'public protocol selection')
    pattern=(r'tcp_conn=(\d+)\s+time=(\d+(?:\.\d+)?)\s+ms' if expected=='TCP' else r'icmp_seq=(\d+)\s+ttl=\d+\s+time=(\d+(?:\.\d+)?)\s+ms')
    matches=re.findall(pattern,result['rawOutput'])
    require('DIFFERENT ADDRESS' not in result['rawOutput'],'foreign public reply')
    require(type(stats['total']) is int and type(stats['rcv']) is int and 0<=stats['rcv']<=stats['total'] and 0<=stats['loss']<=100,'consistent public totals')
    require(matches and len(matches)==stats['rcv'] and len(matches)==len(result['timings']), 'public reply count')
    samples=[];previous=0
    for (seq_text,ms),timing in zip(matches,result['timings']):
        seq=int(seq_text);require(previous<seq<=stats['total'],'public sequence order');previous=seq
        require(Decimal(ms)==Decimal(str(timing['rtt'])), 'public raw/structured RTT mismatch')
        ns=int(Decimal(ms)*1_000_000);require(0<=ns<=60_000_000_000,'bounded public RTT')
        samples.append(((seq-1)*cadence,ns,seq))
    return samples, {'sends':stats['total'],'receives':stats['rcv'],'unanswered':stats['total']-stats['rcv'],
                     'provider_probe':item['probe'],'resolved_address':result['resolvedAddress'],
                     'public_source':True,'protocol':protocol,'timing_scope':'TCP connection establishment' if protocol=='TCP' else 'ICMP echo RTT','assumed_cadence_ns':cadence}

def validate(plan, check_epoch_age=False):
    required = {'schema','base','trace','operator_share_ppm','rate_bps','outages'}
    require(required <= set(plan) and set(plan) <= required|{'epoch','trace_repeat_ns','origin_policy'} and plan['schema'] == 'measured-stream-replay-v1', 'plan fields/schema')
    if 'epoch' in plan:
        epoch=plan['epoch'];require(set(epoch)=={'monotonic_ns','boot_id','marker'},'epoch fields')
        integer(epoch['monotonic_ns'],0,2**63-1,'epoch monotonic timestamp')
        require(isinstance(epoch['boot_id'],str) and len(epoch['boot_id'])==36 and isinstance(epoch['marker'],str) and 0<len(epoch['marker'])<=120,'epoch boot/marker')
        if check_epoch_age:
            require(epoch['boot_id']==Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'epoch boot mismatch')
            require(abs(epoch['monotonic_ns']-time.monotonic_ns())<=300_000_000_000,'epoch within five minutes')
    require(plan.get('origin_policy','first_payload')=='first_payload' and 'epoch' not in plan,'first-payload origin required')
    base = load_base()
    base.validate(plan['base'])
    require(plan['base']['added_rtt_ms'] == 0, 'base fixed delay must be zero')
    trace = plan['trace']
    samples, counts = corpus.samples(trace)
    if 'trace_repeat_ns' in plan:
        integer(plan['trace_repeat_ns'],samples[-1][0]+1,86_400_000_000_000,'trace repeat interval')
    integer(plan['operator_share_ppm'], 0, 1_000_000, 'direction split')
    require(set(plan['rate_bps']) == set(DIRECTIONS), 'directional rate fields')
    for direction in DIRECTIONS:
        integer(plan['rate_bps'][direction], 1, 1_000_000_000_000, 'rate bits/s')
    require(isinstance(plan['outages'], list) and len(plan['outages']) <= 128, 'outage bound')
    for o in plan['outages']:
        require(set(o) == {'start_ns','end_ns','direction','mode'}, 'outage fields')
        integer(o['start_ns'], 0, 86_400_000_000_000, 'outage start')
        integer(o['end_ns'], o['start_ns']+1, 86_400_000_000_000, 'outage end')
        require(o['direction'] in DIRECTIONS and o['mode'] in ('hold','disconnect'), 'outage mode/direction')
    return base, samples, counts

class Schedule:
    def __init__(self, plan, samples, origin_ns, now_ns=None):
        self.plan, self.samples, self.origin = plan, samples, origin_ns
        self.sample_offsets=[sample[0] for sample in samples]
        self.next_free = {direction: origin_ns if now_ns is None else now_ns for direction in DIRECTIONS}
    def outage(self, direction, at):
        t = at - self.origin
        return [o for o in self.plan['outages'] if o['direction']==direction and o['start_ns'] <= t < o['end_ns']]
    def delay(self, direction, stamp):
        # Time-based, sample-and-hold replay; successful measured RTT is treated
        # as injected RTT, not a measured one-way delay or a WAN reconstruction.
        offset = max(0, stamp-self.origin)
        if 'trace_repeat_ns' in self.plan: offset %= self.plan['trace_repeat_ns']
        sample=self.samples[max(0,bisect.bisect_right(self.sample_offsets,offset)-1)]
        share = self.plan['operator_share_ppm']
        if direction == DIRECTIONS[1]: share = 1_000_000-share
        return sample[1]*share//1_000_000, sample[2]
    def schedule(self, direction, stamp, size):
        delay, seq = self.delay(direction, stamp)
        rate = self.plan['rate_bps'][direction]
        serialization = (size*8*1_000_000_000 + rate-1)//rate
        finish = max(stamp, self.next_free[direction])+serialization
        self.next_free[direction] = finish
        due = finish+delay
        # A hold pauses bytes due during its interval. Recheck for overlapping holds.
        while True:
            holds = [self.origin+o['end_ns'] for o in self.outage(direction,due) if o['mode']=='hold']
            if not holds: break
            due = max(holds)
        return due, delay, seq, serialization

def make_proxy(base):
    class ReserveJournal(base.Journal):
        def run(self):
            try:
                with (self.out/'events.jsonl').open('xb') as log, (self.out/'wire.bin').open('xb') as wire:
                    while True:
                        item=self.q.get()
                        if item is None: break
                        if shutil.disk_usage(self.out).free < 8*1024**3+16*1024**2:
                            raise ValueError('8GiB evidence reserve')
                        row,payload=item
                        if payload is not None: wire.write(payload)
                        log.write(json.dumps(row,separators=(',',':'),allow_nan=False).encode()+b'\n')
            except BaseException as error: self.error=repr(error)
    base.Journal=ReserveJournal
    class MeasuredProxy(base.Proxy):
        def __init__(self, plan, out, samples, counts, plan_sha):
            self.plan, self.samples, self.counts, self.plan_sha = plan, samples, counts, plan_sha
            super().__init__(plan['base'], out)
        async def start(self):
            try:
                self.server=await asyncio.start_server(self.accept,self.c['listen_host'],self.c['listen_port'],limit=self.c['chunk_bytes'],backlog=self.c['max_connections'])
                self.port=self.server.sockets[0].getsockname()[1]
                now=time.monotonic_ns();origin=self.plan.get('epoch',{}).get('monotonic_ns',now)
                self.schedule = Schedule(self.plan, self.samples, origin, now)
                self.origin_initialized=False
                ready=dict(schema='measured-stream-ready-v1',listen_host=self.c['listen_host'],listen_port=self.port,
                           upstream_host=self.c['upstream_host'],upstream_port=self.c['upstream_port'],
                           replay_origin_ns=self.schedule.origin,host_boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                           plan_sha256=self.plan_sha,trace=self.plan['trace'],trace_counts=self.counts,
                           scope='Application streams after SOCKS CONNECT; actual RTT split, loss, retransmissions and geographic travel are not measured by this replay.')
                ready['origin_policy']='first_payload';ready['origin_initialized']=False
                temporary=self.out/'ready.tmp';temporary.write_text(json.dumps(ready,indent=2)+'\n');temporary.replace(self.out/'ready.json')
                return ready
            except BaseException:
                if self.server is not None:self.server.close();await self.server.wait_closed()
                await self.journal.close();raise
        async def receive(self,cid,name,r,q,s):
            while True:
                token=await self.capacity.acquire(s)
                try: data=await r.read(token['bytes'])
                except BaseException:
                    self.capacity.release(token); raise
                if not data:
                    self.capacity.release(token); await q.put(None); return
                stamp=time.monotonic_ns();offset=s['received_bytes'];self.capacity.resize(token,len(data))
                s['received_bytes']+=len(data);s['rx'].update(data)
                s['pending_bytes']+=len(data);self.pending+=len(data)
                s['max_pending_bytes']=max(s['max_pending_bytes'],s['pending_bytes']);self.high_pending=max(self.high_pending,self.pending)
                s['max_pending_chunks']=max(s['max_pending_chunks'],s['_credit_chunks'])
                if not self.origin_initialized:
                    # No awaiting between checking and initializing: the first
                    # original stream payload atomically selects the epoch.
                    self.schedule.origin=stamp
                    self.schedule.next_free={direction:stamp for direction in DIRECTIONS}
                    self.origin_initialized=True
                    ready_path=self.out/'ready.json';ready=json.loads(ready_path.read_text())
                    ready['replay_origin_ns']=stamp;ready['origin_initialized']=True
                    temporary=self.out/'ready.tmp';temporary.write_text(json.dumps(ready,indent=2)+'\n');temporary.replace(ready_path)
                due, delay, seq, serial = self.schedule.schedule(name,stamp,len(data))
                self.note(dict(kind='receive',connection=cid,direction=name,stream_offset=offset,received_ns=stamp,scheduled_ns=due,
                               trace_seq=seq,modeled_direction_delay_ns=delay,modeled_serialization_ns=serial,
                               pending_bytes=s['pending_bytes'],global_pending_bytes=self.pending),data)
                if any(o['mode']=='disconnect' for o in self.schedule.outage(name,stamp)):
                    self.note(dict(kind='injected_disconnect',connection=cid,direction=name,stream_offset=offset,received_ns=stamp))
                    raise ConnectionResetError('injected directional outage closed connection')
                q.put_nowait((data,stamp,due,offset,token))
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
                if any(o['mode']=='disconnect' for o in self.schedule.outage(name,began)):
                    self.note(dict(kind='injected_disconnect',connection=cid,direction=name,stream_offset=offset,received_ns=received))
                    raise ConnectionResetError('injected directional outage closed connection')
                # Scheduling delays can move the actual send into a hold.
                while True:
                    holds=[self.schedule.origin+o['end_ns'] for o in self.schedule.outage(name,began) if o['mode']=='hold']
                    if not holds:break
                    await asyncio.sleep(max(0,(max(holds)-time.monotonic_ns())/1e9));began=time.monotonic_ns()
                    if any(o['mode']=='disconnect' for o in self.schedule.outage(name,began)):
                        self.note(dict(kind='injected_disconnect',connection=cid,direction=name,stream_offset=offset,received_ns=received))
                        raise ConnectionResetError('injected directional outage closed connection')
                self.note(dict(kind='write_begin',connection=cid,direction=name,stream_offset=offset,bytes=len(data),sha256=base.sha(data),received_ns=received,scheduled_ns=due,write_started_ns=began))
                w.write(data);s['max_transport_buffer_bytes']=max(s['max_transport_buffer_bytes'],w.transport.get_write_buffer_size());await w.drain()
                ended=time.monotonic_ns();s['tx'].update(data);s['write_completed_bytes']+=len(data)
                s['pending_bytes']-=len(data);self.pending-=len(data);self.capacity.release(token)
                s['max_scheduling_lateness_ns']=max(s['max_scheduling_lateness_ns'],began-due)
                self.note(dict(kind='write_complete',connection=cid,direction=name,stream_offset=offset,bytes=len(data),sha256=base.sha(data),received_ns=received,scheduled_ns=due,write_started_ns=began,write_completed_ns=ended,pending_bytes=s['pending_bytes'],transport_buffer_bytes=w.transport.get_write_buffer_size()))
    return MeasuredProxy

async def run(plan,out,plan_sha):
    base,samples,counts=validate(plan,check_epoch_age=True)
    proxy=make_proxy(base)(plan,out,samples,counts,plan_sha)
    await proxy.start()
    loop=asyncio.get_running_loop()
    import signal
    for sig in (signal.SIGINT,signal.SIGTERM): loop.add_signal_handler(sig,proxy.done.set)
    reason='requested'
    try: await asyncio.wait_for(proxy.done.wait(),plan['base']['lifetime_s'])
    except TimeoutError: reason='finite_lifetime'
    finally: result=await proxy.close(reason)
    return result

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',required=True);parser.add_argument('--plan-sha256',required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args();raw=Path(args.plan).read_bytes()
    require(digest(raw)==args.plan_sha256,'plan digest mismatch')
    result=asyncio.run(run(json.loads(raw),args.output,args.plan_sha256))
    return int(not result['cleanup_complete'] or result['failure'] is not None or result['evidence_error'] is not None)

if __name__=='__main__': raise SystemExit(main())
