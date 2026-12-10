"""Local CAD display, forwarding only controls/state to the robot SDK owner.

Requires an existing SSH loopback tunnel. Never constructs or enables the SDK.
"""
import argparse
import json
import re
import urllib.request
from start_joint_check import make_server
from feather_teleop_ajux.robot_preview import RobotPreview


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--remote-port',type=int,default=8986)
    p.add_argument('--port',type=int,default=8987)
    p.add_argument('--urdf',required=True)
    p.add_argument('--mesh-directory',required=True)
    args=p.parse_args()
    base='http://127.0.0.1:'+str(args.remote_port)
    html=urllib.request.urlopen(base+'/',timeout=5).read().decode()
    token=json.loads(re.search(r'const token=(.*?);',html).group(1))
    def request(path,post=False):
        req=urllib.request.Request(base+'/'+path,headers={'X-Check-Token':token},method='POST' if post else 'GET')
        with urllib.request.urlopen(req,timeout=2) as r:
            raw=r.read()
            return json.loads(raw) if not post else None
    remote_model=request('model')
    preview=RobotPreview(args.urdf,args.mesh_directory,lambda:{})
    if preview.manifest!=remote_model:
        raise RuntimeError('Local and robot model/mesh manifests differ')
    class RemoteCheck:
        execute=True
        display_label='REAL LEFT ARM: robot-local SDK owner. Local CAD assets only. Other joints illustrative; no automatic collision detection.'
        visual_model=preview
        def snapshot(self):return request('state')
        def heartbeat(self):request('heartbeat',True)
        def start(self):request('start',True)
        def freeze(self):request('freeze',True)
        def preview_next(self):raise ValueError('No shadow stepping in physical trial')
    check=RemoteCheck();check.token=token
    server=make_server(check,args.port)
    print('Physical joint display http://127.0.0.1:'+str(args.port),flush=True)
    server.serve_forever()


if __name__=='__main__':main()
