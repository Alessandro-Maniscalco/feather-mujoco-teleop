"""Explicit attended left-arm SDK owner. Preflight is read-only by default.

--initialize-left accepts the already confirmed supported-arm initialization.
Native motor initialization removes torque. Start remains a browser action.
Do not kill an enabled holding owner: arrange physical support/handoff first.
"""
import argparse
import hashlib
import json
import signal
import sys
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'ajux/src'))
from feather_teleop_ajux.supervised_joint_owner import SupervisedJointOwner
from feather_teleop_ajux.robot_preview import RobotPreview
from start_joint_check import make_server

HASHES={
    'robot/actuator_systems/arms_system.py':'dbcda734f1e77ff14ef47fe2a4695038703b3b181b86faaa5c288773ce07ca07',
    'robot/actuators/telemetry.py':'3b0ec44972424feda5bc4f0eb448bcfc938488e56f62c6d07da14ea1d5a3b562',
    'robot/robot.py':'0f07a357ef8cabc784bfe288fd0ec1c3b74d19530b34b594ac36c523318f1a04',
}
FIELDS=('shoulder_pitch_motor','shoulder_roll_motor','shoulder_yaw_motor','elbow_motor',
        'wrist_yaw_motor','wrist_pitch_motor','wrist_roll_motor')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--initialize-left',action='store_true')
    p.add_argument('--port',type=int,default=8986)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--mesh-directory',type=Path)
    args=p.parse_args()
    # Importing definitions and saved config does not construct the robot.
    import feathersdk
    from feathersdk.configs import load_configs
    from feathersdk.robot import robot as robot_module
    from feathersdk.robot.actuator_systems import arms_system as arm_module
    from feathersdk.robot.actuators.telemetry import FeatherTelemetry
    from feathersdk.utils import get_calibration_state_dir, get_pid_file_path
    source=Path(feathersdk.__file__).parent
    for relative,expected in HASHES.items():
        if hashlib.sha256((source/relative).read_bytes()).hexdigest()!=expected:
            raise RuntimeError('Installed SDK source changed: '+relative)
    config=load_configs(Path('/feathersys/configs/robot_conf.py'))
    pid=get_pid_file_path()
    if pid.exists():
        import os
        old=int(pid.read_text().strip())
        try:os.kill(old,0)
        except ProcessLookupError:pass
        else:raise RuntimeError('Existing SDK owner present; will not override')
    left=config.arms_system_config.left_arm
    reduced={}
    for field in FIELDS:
        m=getattr(left,field)
        saved=get_calibration_state_dir()/(m.name+'.json')
        if not saved.is_file():raise RuntimeError('Missing saved calibration: '+m.name)
        saved_json=json.loads(saved.read_text())
        if not saved_json.get('calibrated',False):raise RuntimeError('Saved calibration is not valid: '+m.name)
        reduced[field]=m.model_copy(update=dict(max_velocity=min(m.max_velocity*.1,.05),
                                               max_acceleration=min(m.max_acceleration*.1,.2),
                                               max_jerk=min(m.max_jerk*.1,1.)))
    left=left.model_copy(update=dict(reduced,on_abort_action='freeze'))
    config=config.model_copy(update=dict(
        arms_system_config=config.arms_system_config.model_copy(update=dict(left_arm=left,right_arm=None)),
        neck_system_config=None,torso_system_config=None,navigation_system_config=None,
        manipulation_system_config=None,battery_service_config=None,camera_service_config=None,
        odometry_service_config=None,data_monitor_service_config=None,
        set_atexit_handler=False,set_signal_handlers=False,kill_on_failed_abort=False))
    urdf=Path(config.urdf_path)
    tree=ET.parse(urdf).getroot()
    joints={j.get('name'):j for j in tree.findall('joint')}
    left_names={getattr(left,f).urdf_joint_name for f in FIELDS}
    illustrative={name:0. for name,j in joints.items() if j.get('type')!='fixed' and name not in left_names}
    preview=RobotPreview(urdf,args.mesh_directory or urdf.parent.parent/'meshes',lambda:illustrative)
    print(json.dumps(dict(preflight='passed',left_only=True,saved_calibration_only=True,
                          initialization_removes_torque=True,velocity_cap_rad_s=.05,
                          gravity_compensation=left.apply_gravity_compensation,
                          model_sha256=preview.model_sha256)),flush=True)
    if not args.initialize_left:return
    lock,telem_lock=threading.RLock(),threading.RLock()
    original_update=FeatherTelemetry.update_telemetry
    def update(self,*a,**kw):
        with telem_lock:return original_update(self,*a,**kw)
    FeatherTelemetry.update_telemetry=update
    # Fail closed on missing calibration. No fallback recalibration/home.
    def load_only(self,allow_load=None):
        arm_module.calibrate_actuator_group(list(self.actuators_by_name.values()),
                                            allow_load=True,only_load=True,home=False)
    arm_module.Robstride7MArm.recalibrate=load_only
    original_step=arm_module.Robstride7MArm._thread_step
    holder={}
    def step(self):
        # Poll while Enable is waiting for seven motor acknowledgements.
        # This branch performs no operation commands, even if _enabled flips
        # during polling. Execution remains serialized after enable.
        if not self._enabled:
            for motor in self.actuators_by_name.values():
                if motor.initialized:
                    motor.trigger_feedback_frame(update_hz=self.config.operating_frequency,block=False)
            return
        with lock:
            check=holder.get('check')
            if check is not None:check.native_guard()
            if check is not None and check.inhibit_native:return
            return original_step(self)
    arm_module.Robstride7MArm._thread_step=step
    robot=robot_module.FeatherRobot(config)
    arm=robot.arms_system.left_arm
    limits={}
    for motor in arm.motor_order:
        if motor.config.max_velocity>.05 or motor.config.max_acceleration>.2 or motor.config.max_jerk>1:
            raise RuntimeError('Actual constructed SDK motor exceeds commissioning restrictions')
        name=motor.config.urdf_joint_name
        bound=joints[name].find('limit')
        calibrated=motor.calibration_state.calibrated_angle_range
        if not motor.calibration_state.calibrated:raise RuntimeError('Calibration not loaded')
        limits[name]=(max(float(bound.get('lower')),motor.config.angle_range[0],calibrated[0]),
                      min(float(bound.get('upper')),motor.config.angle_range[1],calibrated[1]),
                      min(float(bound.get('effort')),motor.config.max_torque))
    check=SupervisedJointOwner(arm,limits,args.output,visual_model=preview,lock=lock,telemetry_lock=telem_lock)
    # Only this restricted instance uses position-derived velocity, including
    # native Enable/Freeze planner seeds. Vendor source remains unchanged.
    def current_values():
        rows=check.measured
        if len(rows)!=7:raise RuntimeError('No coherent position estimate for planner seed')
        return ([rows[m.config.urdf_joint_name]['position_rad'] for m in arm.motor_order],
                [rows[m.config.urdf_joint_name]['velocity_rad_s'] for m in arm.motor_order],
                [0.]*7)
    arm._get_current_motor_values=current_values
    holder['check']=check
    def handle_signal(signum,frame):
        check.freeze('process_signal_'+str(signum))
        if not arm._enabled:
            check.diagnostics.close()
            robot.abort()
            raise SystemExit(0)
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):signal.signal(sig,handle_signal)
    server=make_server(check,args.port)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    print('Disabled left SDK owner ready, browser port '+str(args.port),flush=True)
    # Keep the owner alive after Freeze; exiting its communication threads can
    # remove support. Deliberate site handoff is required before termination.
    while True:
        try:check.tick()
        except Exception:check.freeze('owner_loop_fault')
        time.sleep(.02)


if __name__=='__main__':main()
