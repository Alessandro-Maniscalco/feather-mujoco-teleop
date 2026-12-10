"""Robot-local supervisor for the attended bounded seven-joint test.

No SDK construction or robot lifecycle. Default is read-only preflight. Execute
only with an attended physical stop and the existing restricted sole owner.
Browser Freeze remains authoritative. This is commissioning, not teleoperation.
"""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import threading
import time
import urllib.request


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute-attended',action='store_true')
    p.add_argument('--port',type=int,default=8986)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--max-duration',type=float,default=120.)
    args=p.parse_args()
    if not 0<args.max_duration<=180:raise ValueError('Bounded supervision duration required')
    base='http://127.0.0.1:'+str(args.port)+'/'
    html=urllib.request.urlopen(base,timeout=2).read().decode()
    token=json.loads(re.search(r'const token=(.*?);',html).group(1))
    def call(route,post=False):
        req=urllib.request.Request(base+route,method='POST' if post else 'GET',headers={'X-Check-Token':token})
        with urllib.request.urlopen(req,timeout=.5) as r:
            raw=r.read();return json.loads(raw) if not post else None
    state=call('state')
    if not args.execute_attended:
        print(json.dumps({k:state.get(k) for k in ('status','reason','can_start','motors_enabled')}));return
    quit=threading.Event();errors=[];pulse_times=[]
    def pulse():
        while not quit.is_set():
            try:
                before=time.monotonic();call('heartbeat',True)
                pulse_times.append((before,time.monotonic()))
            except Exception as e:errors.append(type(e).__name__)
            quit.wait(.05)
    def interrupted(signum,frame):raise KeyboardInterrupt('supervisor_signal_'+str(signum))
    for sig in (signal.SIGHUP,signal.SIGTERM,signal.SIGINT):signal.signal(sig,interrupted)
    thread=threading.Thread(target=pulse,daemon=True);thread.start()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    f=args.output.open('x');os.chmod(args.output,0o600)
    started=False;last=None;begin=time.monotonic()
    try:
        while not state['can_start'] and time.monotonic()-begin<5:
            time.sleep(.05);state=call('state')
        if not state['can_start'] or state['motors_enabled']:
            raise RuntimeError('Disabled fresh stationary owner required')
        run=state['run_id'];call('start',True);started=True
        while time.monotonic()-begin<args.max_duration:
            if errors:raise RuntimeError('Supervisor heartbeat failed')
            state=call('state')
            if state['run_id']!=run:raise RuntimeError('Owner session changed')
            f.write(json.dumps(dict(supervisor_observed_s=time.monotonic(),**state),allow_nan=False)+'\n');f.flush()
            key=(state['status'],state['phase'])
            if key!=last:
                print(json.dumps({k:state.get(k) for k in ('status','reason','phase','step','motors_enabled')}),flush=True);last=key
            if state['status'] in ('holding','blocked','complete'):
                print('FINAL '+json.dumps(dict(status=state['status'],reason=state['reason'],
                                              recorded_endpoints=len(state['results']),
                                              accurate_endpoints=sum(r.get('met_tolerance',True) for r in state['results']))),flush=True)
                break
            time.sleep(.05)
        else:raise RuntimeError('Supervised test time budget exhausted')
    except BaseException as e:
        print('SUPERVISOR STOP '+type(e).__name__+': '+str(e),flush=True)
        if started:
            try:call('freeze',True)
            except Exception:pass
    finally:
        quit.set();thread.join(1);f.close()
        times=[end for _,end in pulse_times]
        summary=dict(pulses=len(times),maximum_request_ms=max((b-a for a,b in pulse_times),default=0)*1000,
                     maximum_interval_ms=max((b-a for a,b in zip(times,times[1:])),default=0)*1000)
        args.output.with_suffix('.timing.json').write_text(json.dumps(summary,indent=2))


if __name__=='__main__':main()
