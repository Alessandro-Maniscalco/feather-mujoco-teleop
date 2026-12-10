"""Run exact installed SDK arm method bodies on fake motors, never SDK hardware.

Only an explicit method allowlist is compiled, with annotations/decorators
removed. SDK constructors, initialization, enable/disable/home and imports are
never executed. Requires a caller-supplied source hash. Native Ruckig computes
trajectories; the motor sink records parameters without any device access.
"""
from __future__ import annotations
import argparse
import ast
import hashlib
import json
import threading
from enum import Enum,IntEnum
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from ruckig import Ruckig,InputParameter,OutputParameter,Result,Trajectory,ControlInterface

METHODS={'set_targets','_set_targets_helper','_control_ruckig','_get_current_motor_values',
         '_set_current_ruckig_values','clean_parameters','capture_position','freeze','set_control_mode'}


class FakeTelemetry:
    PARAMS=SimpleNamespace(FB_POSITION='position',FB_VELOCITY='velocity')
    def __init__(self,q):self.position=q;self.velocity=0.
    def get_latest_value(self,param):return getattr(self,param)


class FakeMotor:
    def __init__(self,name,q):
        self.name=name
        self.config=SimpleNamespace(default_op_kp=8.,default_op_kd=2.,max_velocity=.7,
                                    max_acceleration=30.,max_jerk=100.)
        self.telemetry=FakeTelemetry(q)
        self.PARAMS=self.telemetry.PARAMS
        self.records=[]
    def operation_command(self,**kwargs):self.records.append(dict(kwargs))
    def get_param(self,param):return self.telemetry.get_latest_value(param)
    def trigger_feedback_frame(self,*args,**kwargs):raise AssertionError('Feedback request is forbidden in replay')


def load_replay(source,expected_hash):
    raw=Path(source).read_bytes()
    if hashlib.sha256(raw).hexdigest()!=expected_hash:raise ValueError('SDK source fingerprint mismatch')
    tree=ast.parse(raw);arm=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Robstride7MArm')
    nodes=[]
    for n in tree.body:
        if isinstance(n,ast.ClassDef) and n.name in ('ArmsControlMode','_ManualTargetIndices'):
            nodes.append(n)
    for n in arm.body:
        if isinstance(n,ast.FunctionDef) and n.name in METHODS:
            n.decorator_list=[];n.returns=None
            for a in n.args.posonlyargs+n.args.args+n.args.kwonlyargs:a.annotation=None
            nodes.append(n)
    found={n.name for n in nodes if isinstance(n,ast.FunctionDef)}
    if found!=METHODS:raise ValueError('Installed SDK method set differs from the reviewed contract')
    namespace=dict(np=np,Enum=Enum,IntEnum=IntEnum,UniqueIntEnum=IntEnum,UniqueEnum=Enum,RobstrideMotor=FakeMotor,ensure=lambda v:v)
    exec(compile(ast.Module(body=nodes,type_ignores=[]),'<source-hashed-sdk-fake-replay>','exec'),namespace)
    methods={name:namespace[name] for name in METHODS}
    replay=type('FakeSDK020Arm',(),methods)
    obj=replay()
    obj.motor_order=[FakeMotor('fake_'+str(i),0.) for i in range(7)]
    obj.actuators_by_name={m.name:m for m in obj.motor_order}
    obj._ruckig=Ruckig(7,.02);obj._ruckig_input=InputParameter(7);obj._ruckig_output=OutputParameter(7)
    obj._RuckigResult=Result;obj._ruckig_lock=threading.RLock()
    obj._control_mode=namespace['ArmsControlMode'].Targets
    obj.config=SimpleNamespace(apply_gravity_compensation=True)
    obj._manual_targets=np.zeros((7,len(namespace['_ManualTargetIndices'])))
    obj._gravity=np.zeros(7);obj._last_ruckig_position_sent=np.zeros(7)
    obj._ruckig_target_positions=np.zeros(7);obj._ruckig_target_velocities=np.zeros(7);obj._ruckig_target_accelerations=np.zeros(7)
    obj._ruckig_max_velocity=np.full(7,.7);obj._ruckig_max_acceleration=np.full(7,30.);obj._ruckig_max_jerk=np.full(7,100.)
    obj._ruckig_input.current_position=[0.]*7;obj._ruckig_input.current_velocity=[0.]*7;obj._ruckig_input.current_acceleration=[0.]*7
    obj.clean_parameters()
    return obj


def clone_input(value):
    result=InputParameter(7)
    for name in ['current_position','current_velocity','current_acceleration','target_position',
                 'target_velocity','target_acceleration','max_velocity','max_acceleration','max_jerk']:
        setattr(result,name,list(getattr(value,name)))
    return result


def run(source,expected_hash):
    arm=load_replay(source,expected_hash);checks=[]
    arm.set_targets(positions={m.name:.02 for m in arm.motor_order})
    for _ in range(30):arm._control_ruckig()
    q=np.array([m.records[-1]['angle'] for m in arm.motor_order])
    assert np.max(abs(q-.02))<1e-9
    assert all(r['clamp'] for m in arm.motor_order for r in m.records)
    checks.append('exact SDK set_targets/control_ruckig reaches fake joint goals with clamping requests')
    arm._gravity=np.arange(7,dtype=float)*.1
    arm._control_ruckig()
    assert all(abs(m.records[-1]['torque']-arm._gravity[i])<1e-12 for i,m in enumerate(arm.motor_order))
    checks.append('existing SDK gravity enters operation torque without a second feedforward')
    arm.set_targets(max_velocities={m.name:.2 for m in arm.motor_order})
    for m in arm.motor_order:m.telemetry.position=-.03
    before=np.array(arm._ruckig_input.current_position)
    arm.freeze(clean_parameters=False)
    assert np.allclose(arm._ruckig_max_velocity,.2)
    assert np.allclose(arm._ruckig_input.current_position,-.03)
    freeze_jump=float(np.max(abs(before-np.array(arm._ruckig_input.current_position))))
    checks.append('freeze without clean preserves explicit caps but resets current planner position')
    arm.freeze()
    assert np.allclose(arm._ruckig_max_velocity,.7)
    checks.append('default freeze restores configured derivative caps')
    # Compare braking physics on native Ruckig, with no physical SDK call.
    braking=[]
    for velocity in [.05,.2,.7]:
        ip=InputParameter(7);ip.current_position=[0.]*7;ip.current_velocity=[velocity]+[0.]*6;ip.current_acceleration=[0.]*7
        ip.max_velocity=[.7]*7;ip.max_acceleration=[30.]*7;ip.max_jerk=[100.]*7
        ip.target_velocity=[0.]*7;ip.target_acceleration=[0.]*7;ip.control_interface=ControlInterface.Velocity
        path=Trajectory(7);result=Ruckig(7,.02).calculate(ip,path)
        if int(result)<0:raise ValueError('Native braking planner rejected fixture')
        end=path.at_time(path.duration)[0]
        braking.append(dict(initial_velocity_rad_s=velocity,stop_s=path.duration,joint_travel_rad=end[0],
                            illustrative_1m_lever_travel_m=abs(end[0])))
    return dict(scope='Source-hashed installed SDK method bodies on fake motors; native Ruckig, no SDK import or hardware',
                sdk_source_sha256=expected_hash,checks=checks,freeze_commanded_position_reset_rad=freeze_jump,
                braking=braking,hardware_commands_sent=False,execution_authorized=False,
                notes=['Fake gains/gravity/positions are fixtures, not measured physical motor behavior.',
                       'One-metre lever is illustrative, not full robot FK or physical stopping.',
                       'Collision checks, clock/coherence and physical acceptance remain independent.'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',required=True);p.add_argument('--sha256',required=True);p.add_argument('--output',type=Path)
    a=p.parse_args();text=json.dumps(run(a.source,a.sha256),indent=2)+'\n'
    if a.output:a.output.write_text(text)
    else:print(text,end='')
