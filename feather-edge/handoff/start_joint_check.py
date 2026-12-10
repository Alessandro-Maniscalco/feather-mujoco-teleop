"""Left-arm commissioning display, attached to the existing qualified owner.

CLI runs only a labelled synthetic demo. At the site call serve_check(check)
inside the approved sole owner with a JointCheck(execute=True). No factory or
SDK lifecycle is hidden in this script. Bind loopback and use an SSH tunnel.
"""
from __future__ import annotations
import argparse
import dataclasses
import json
import math
import secrets
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'ajux/src'))
from feather_teleop_ajux.joint_check import JointCheck

HTML = r'''<!doctype html><meta charset="utf-8"><title>Left-arm joint check</title>
<style>body{font:17px system-ui;background:#121b27;color:#edf3ff;margin:24px}
button{font:inherit;padding:16px;margin:8px;border:0;border-radius:8px}#freeze{background:#e84949;color:white;font-size:24px}
#controls{position:sticky;top:0;background:#121b27;z-index:2;padding:4px}
canvas{background:#192739;width:100%;height:520px;border:1px solid #71869c;display:block}td,th{padding:5px 14px;text-align:right}pre{white-space:pre-wrap;overflow-wrap:anywhere}.warn{color:#ffcf6a}</style>
<h1>Left arm: measured versus expected</h1><p class="warn">__LABEL__</p>
<p>One joint at a time: +5°, baseline, −5°, baseline. Right arm, torso, head and base remain parked.</p>
<div id="controls"><button id="start">Start all seven left joints</button><button id="next">Next shadow endpoint</button><button id="freeze">FREEZE / HOLD</button></div>
<p id="status">Connecting</p><canvas id="view" width="900" height="520"></canvas>
<p id="view-note">Loading actual robot URDF meshes. Left: measured. Right: expected endpoint.</p>
<table><thead><tr><th>Joint</th><th>Measured °</th><th>Target °</th><th>Error °</th><th>Velocity °/s</th><th>Effort Nm</th><th>Age upper ms</th></tr></thead><tbody id="rows"></tbody></table>
<pre id="log"></pre><script>
const token=__TOKEN__;window.checkToken=token;window.robotModelReady=false;
let outstanding=false,heartbeatOutstanding=false;
async function command(action){let r=await fetch('/'+action,{method:'POST',headers:{'X-Check-Token':token}});if(!r.ok)document.getElementById('status').textContent=await r.text()}
document.getElementById('start').onclick=()=>command('start');document.getElementById('freeze').onclick=()=>command('freeze');
document.getElementById('next').onclick=()=>command('preview_next');
function show(s){let step=s.step;document.getElementById('status').textContent=s.status.toUpperCase()+' '+s.reason+' | phase '+Math.min(s.phase+1,s.phases)+'/'+s.phases+(step?' | '+step.joint+' '+(step.delta_rad*180/Math.PI).toFixed(1)+'°':'');
document.getElementById('start').disabled=!(s.can_start??(s.status==='idle'))||!window.robotModelReady;document.getElementById('next').disabled=s.status!=='shadow_preview';let rows=document.getElementById('rows');rows.replaceChildren();
for(let [name,j]of Object.entries(s.measured)){if(!(name in s.target_rad))continue;let tr=document.createElement('tr');
for(let v of [name,j.position_rad*180/Math.PI,s.target_rad[name]*180/Math.PI,(s.target_rad[name]-j.position_rad)*180/Math.PI,j.velocity_rad_s*180/Math.PI,j.effort_nm,j.age_upper_s*1000]){let td=document.createElement('td');td.textContent=typeof v==='number'?v.toFixed(2):v;tr.appendChild(td)}rows.appendChild(tr)}
if(window.robotPreview)window.robotPreview(s);document.getElementById('log').textContent='Logging '+JSON.stringify(s.logging)+'\nRun '+s.run_id+'\nRecorded endpoints '+s.results.length+(s.identification_only?' | IDENTIFICATION: accuracy failures recorded':'');
}
async function pulse(){if(heartbeatOutstanding||document.hidden)return;heartbeatOutstanding=true;try{await command('heartbeat')}catch(e){document.getElementById('status').textContent='HEARTBEAT DISCONNECTED'}finally{heartbeatOutstanding=false}}
async function poll(){if(outstanding)return;outstanding=true;try{let r=await fetch('/state',{headers:{'X-Check-Token':token}});if(!r.ok)throw Error('state unavailable');show(await r.json())}catch(e){document.getElementById('status').textContent='DISCONNECTED: robot-local watchdog must hold';}finally{outstanding=false}}
setInterval(pulse,75);setInterval(poll,75);pulse();poll();window.addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();command('freeze')}});
document.addEventListener('visibilitychange',()=>{if(document.hidden)command('freeze')});
</script><script type="importmap">{"imports":{"three":"/viewer/vendor/three.module.js"}}</script><script type="module" src="/viewer/robot.js"></script>'''


def make_server(check, port=8985):
    viewer=Path(__file__).parent/'viewer'
    static={str(p.relative_to(Path(__file__).parent)).replace('\\','/'):p
            for p in viewer.rglob('*') if p.is_file()}
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass  # Never put browser token or raw request into logs.

        def reply(self, status, body, content='application/json'):
            raw=body.encode() if isinstance(body,str) else body
            self.send_response(status)
            self.send_header('Content-Type',content)
            self.send_header('Content-Length',str(len(raw)))
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(raw)

        def authorized(self):
            value=self.headers.get('X-Check-Token','')
            return secrets.compare_digest(value,check.token)

        def valid_host(self):
            return self.headers.get('Host') in ('127.0.0.1:'+str(self.server.server_port),'localhost:'+str(self.server.server_port))

        def do_GET(self):
            if not self.valid_host():self.reply(403,'{}');return
            path=urlsplit(self.path).path
            if path=='/':
                label=getattr(check,'display_label',None) or ('PHYSICAL TRIAL: qualified sole owner, supporting Freeze' if check.execute else 'SYNTHETIC / SHADOW ONLY: no physical robot, motor or SDK')
                self.reply(200,HTML.replace('__TOKEN__',json.dumps(check.token)).replace('__LABEL__',label),'text/html; charset=utf-8')
            elif path=='/state' and self.authorized():
                try:self.reply(200,json.dumps(check.snapshot(),allow_nan=False))
                except Exception:self.reply(503,'{"error":"preview unavailable"}')
            elif path=='/model' and self.authorized() and check.visual_model is not None:
                self.reply(200,json.dumps(check.visual_model.manifest,allow_nan=False))
            elif path.startswith('/mesh/') and self.authorized() and check.visual_model is not None:
                asset=check.visual_model.assets.get(path[len('/mesh/'):])
                if asset is None:self.reply(404,'{}')
                else:self.reply(200,asset.read_bytes(),'application/octet-stream')
            elif path.lstrip('/') in static:
                self.reply(200,static[path.lstrip('/')].read_bytes(),'text/javascript' if path.endswith('.js') else 'text/plain')
            else:self.reply(403,'{"error":"request denied"}')

        def do_POST(self):
            if not self.valid_host() or not self.authorized():
                self.reply(403,'{"error":"request denied"}');return
            action=urlsplit(self.path).path
            try:
                if action=='/heartbeat':check.heartbeat()
                elif action=='/start':check.start()
                elif action=='/freeze':check.freeze()
                elif action=='/preview_next':check.preview_next()
                else:self.reply(404,'{"error":"unknown action"}');return
                self.reply(200,'{}')
            except Exception as exc:
                # Only controlled class-level errors, no credentials/tracebacks.
                self.reply(409,json.dumps({'error':str(exc)}))
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    server.daemon_threads=True
    return server


def serve_check(check, *, port=8985, before_tick=None, quit_event=None):
    """Called by the sole owner's orchestration thread. Returns after shutdown.

    before_tick is for synthetic demo advancement only. Physical telemetry is
    supplied by the actual SDK owner. Browser loss triggers supporting Stop.
    """
    quit_event=quit_event or threading.Event()
    server=make_server(check,port)
    thread=threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    print('Joint display: http://127.0.0.1:'+str(server.server_port),flush=True)
    try:
        while not quit_event.wait(check.options.tick_s):
            if before_tick is not None:before_tick()
            check.tick()
    finally:
        try:check.freeze('display_shutdown')
        finally:
            server.shutdown();server.server_close();thread.join(1.)
            check.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo',action='store_true')
    parser.add_argument('--port',type=int,default=8985)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--urdf',type=Path,default=root/'runtime/sdk020-build/resume-site/model/urdf/URDF_C_Arm_03.urdf')
    parser.add_argument('--mesh-directory',type=Path,default=root/'runtime/sdk020-build/resume-site/model/meshes')
    args=parser.parse_args()
    if not args.demo:
        parser.error('Physical startup requires in-process reviewed owner binding; no standalone SDK factory')
    import importlib.util
    spec=importlib.util.spec_from_file_location('joint_check_fixture',root/'handoff/sdk020_rehearsal.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    import xml.etree.ElementTree as ET
    from feather_teleop_ajux.robot_preview import RobotPreview
    from feather_teleop_ajux.arm_kinematics import ArmKinematics
    from feather_teleop_ajux.joint_check import geometry_from_kinematics
    tree=ET.parse(args.urdf).getroot()
    nodes={j.get('name'):j for j in tree.findall('joint') if j.get('type')!='fixed'}
    parked={}
    for name,node in nodes.items():
        lim=node.find('limit')
        parked[name]=0. if node.get('type')=='continuous' else min(float(lim.get('upper')),max(float(lim.get('lower')),0.))
    if 'TwC' in parked:parked['TwC']=-.30  # Declared display fixture, not robot feedback.
    owner=module.FakeOwner()
    for j in owner.profile.joints:owner.motors[j.motor].telemetry.values['p']=j.to_motor(parked[j.name])
    visual=RobotPreview(args.urdf,args.mesh_directory,lambda:parked)
    joints=tuple(dataclasses.replace(j,lower=float(nodes[j.name].find('limit').get('lower')),
        upper=float(nodes[j.name].find('limit').get('upper'))) for j in owner.profile.joints)
    owner.profile=dataclasses.replace(owner.profile,model_sha256=visual.model_sha256,joints=joints)
    parameters={k:dict(position='p',velocity='v',effort='t') for k in owner.motors}
    from feather_teleop_ajux.sdk020_bridge import SDK020FeedbackReader,ClockMapping
    owner.reader=SDK020FeedbackReader(owner.profile,owner.motors,parameters,ClockMapping(.001,0.,.001),owner.lock,lambda:owner.observed)
    bindings={}
    for side in ('left','right'):
        names={j.name for j in joints if j.side==side}
        parents={nodes[name].find('parent').get('link') for name in names}
        terminal=[nodes[name].find('child').get('link') for name in names if nodes[name].find('child').get('link') not in parents]
        bindings[side]=dict(link=terminal[0],position_m=[0,0,0],quaternion_xyzw=[0,0,0,1])
    kin=ArmKinematics(owner.profile,args.urdf,bindings)
    nonarm={n:v for n,v in parked.items() if n not in {j.name for j in joints}}
    geometry=geometry_from_kinematics(kin,lambda:nonarm)
    bridge=owner.bridge()
    check=JointCheck(bridge,lambda:dict(version=1),execute=False,site_id='synthetic-demo',
                     tool_sha256='0'*64,directory=args.output,geometry=geometry,visual_model=visual)
    # Shadow preview deliberately never moves measured feedback to the target.
    try:serve_check(check,port=args.port,before_tick=lambda:owner.advance(.02))
    except KeyboardInterrupt:pass
    finally:bridge.close()


if __name__=='__main__':main()
