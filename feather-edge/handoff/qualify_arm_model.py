"""Offline native IK rehearsal on the supplied Feather URDF, not physical limits.

Synthesizes explicit parked states and targets. Never imports SDK or MuJoCo,
does not load meshes, open hardware, measure a controller or qualify collision.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import pinocchio as pin

base=Path(__file__).resolve().parents[1]
for candidate in (base/'ajux/src',base/'src'):
    if candidate.exists():sys.path.insert(0,str(candidate))
from feather_teleop_ajux.arm_kinematics import ArmKinematics
from feather_teleop_ajux.site_contract import JointMap,SiteProfile


def run(urdf):
    root=ET.parse(urdf).getroot()
    nodes={j.get('name'):j for j in root.findall('joint') if j.get('type')!='fixed'}
    joints=[];measured={};bindings={}
    arm_names={side:[n+letter for n in ('Sp','Sr','Sw','Ep','Ww','Wr','Wp')]
               for side,letter in [('left','L'),('right','R')]}
    for name,node in nodes.items():
        limit=node.find('limit')
        measured[name]=0. if node.get('type')=='continuous' else (float(limit.get('lower'))+float(limit.get('upper')))/2
    for side,names in arm_names.items():
        parents={nodes[n].find('parent').get('link') for n in names}
        terminal=[nodes[n].find('child').get('link') for n in names if nodes[n].find('child').get('link') not in parents]
        if len(terminal)!=1:raise ValueError('Cannot identify unique arm chain terminal')
        # Zero offset at the source terminal link is explicit fixture geometry,
        # NOT the calibrated wrist/gripper TCP on a physical robot.
        bindings[side]=dict(link=terminal[0],position_m=[0.,0.,0.],quaternion_xyzw=[0.,0.,0.,1.])
        for name in names:
            limit=nodes[name].find('limit')
            joints.append(JointMap(name,'fake_'+name,side,1,0.,float(limit.get('lower')),
                                   float(limit.get('upper')),.5,2.,20.,10.))
    profile=SiteProfile('0.2.0',hashlib.sha256(Path(urdf).read_bytes()).hexdigest(),tuple(joints),.25,.002,
                        maximum_field_skew_s=.005,maximum_joint_skew_s=.01)
    model=ArmKinematics(profile,urdf,bindings)
    rng=np.random.default_rng(20261008)
    results=[]
    for case in range(60):
        goal_states=dict(measured)
        active=('left','right') if case%3==0 else (('left',) if case%3==1 else ('right',))
        for j in joints:
            if j.side in active:
                goal_states[j.name]=float(np.clip(measured[j.name]+rng.uniform(-.04,.04),j.lower,j.upper))
        goals={s:dict(position_m=p.translation.tolist(),quaternion_xyzw=pin.Quaternion(p.rotation).coeffs().tolist())
               for s,p in model.poses(goal_states).items()}
        result=model.solve(measured,goals,active)
        if not result['converged']:raise AssertionError(f'URDF IK case {case}: {result}')
        results.append(dict(case=case,active=list(active),solve_ms=result['solve_ns']/1e6,
                            iterations=result['iterations'],errors=result['errors']))
    times=np.array([r['solve_ms'] for r in results])
    return dict(scope='Static supplied-URDF native IK, synthetic states/targets/TCP; no SDK/MuJoCo/physical acceptance',
                model_sha256=profile.model_sha256,pinocchio_version=pin.__version__,cases=results,
                timing_ms=dict(p50=float(np.percentile(times,50)),p95=float(np.percentile(times,95)),p99=float(np.percentile(times,99))),
                execution_authorized=False,hardware_initialized=False,
                notes=['Fixture derivatives/effort/clock and terminal TCP are not hardware defaults.',
                       'Uncertainty, collisions, exact SDK trajectories and camera/Quest endpoints are not tested here.'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--urdf',required=True);p.add_argument('--output',type=Path)
    args=p.parse_args();text=json.dumps(run(args.urdf),indent=2)+'\n'
    if args.output:args.output.write_text(text)
    else:print(text,end='')
