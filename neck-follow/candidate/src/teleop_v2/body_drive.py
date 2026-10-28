"""SDK-shaped robot-relative base setpoints and finite wheel references.

No input, actuator or collision authority. The containing owner must bind fresh
L3 intent, admit steering/full-body/root proof, and brake on release/Stop/loss.
Continuous wheel roll is geometrically invariant, not dynamically unconstrained.
"""
from dataclasses import dataclass
import math,time
import mujoco,numpy as np
from .base_kinematics import SwerveModule,wheel_command,normalize_drive_speeds
from .body_dynamics import WheelLimits
from .body_limits import BodyMotionProfile
from .wheel_geometry import POLICY
from .model import finite_vector
from .motion import JointState,MotionGenerator,PolynomialTrajectory,brake_bounds
from .rate_policy import rate_components


@dataclass(frozen=True)
class BaseSetpoint:
    steering: tuple
    drive_velocity: tuple
    aligned: bool
    brake_before_steering: bool = False


class BaseKinematics:
    def __init__(self,model,body_limits,wheel_limits,*,stop_policy='full_state_rest_v1'):
        if (model.wheel_geometry_policy!=POLICY or type(body_limits) is not BodyMotionProfile or
                type(wheel_limits) is not WheelLimits):
            raise ValueError('explicit_calibrated_simulation_base_model_required')
        if type(stop_policy)is not str or stop_policy not in('full_state_rest_v1','rolling_planar_speed_v1','rhoda_aligned_v1','rhoda_live_v1'):
            raise ValueError('explicit_steering_entry_policy_required')
        self.stop_policy=stop_policy
        self.model,self.body_limits,self.wheel_limits=model,body_limits,wheel_limits
        m=model.mj;scratch=mujoco.MjData(m)
        # Robot-frame calibration at declared neutral steering, including
        # actual pinned tire centers. This is scratch FK, never plant qpos.
        mujoco.mj_kinematics(m,scratch)
        base=m.body('base_link').id;rotation=scratch.xmat[base].reshape(3,3).T
        records={r['body']:r for r in model.wheel_geometry};modules=[]
        for side in ('right','left','center'):
            record=records['wheel_link_'+side+'_1'];geom=m.geom(record['contact_name']).id
            offset=rotation@(scratch.geom_xpos[geom]-scratch.xpos[base])
            index=17+len(modules);radius=float(m.geom_size[geom,0])
            modules.append(SwerveModule(float(offset[0]),float(offset[1]),radius,1,1,
                float(body_limits.lower[index]),float(body_limits.upper[index])))
        self.modules=tuple(modules);self.previous=None;self.aligned=False
        self.tolerance=.02;self.hysteresis=math.radians(20)
        self.phase='drive'

    def withdraw(self):
        self.previous=None;self.aligned=False;self.phase='drive'

    def request(self,forward_m_s,yaw_rad_s,measured_steering):
        measured=finite_vector(measured_steering,3,'measured named steering')
        if any(type(v)not in(int,float)or not math.isfinite(v)for v in (forward_m_s,yaw_rad_s)):
            raise ValueError('finite_robot_relative_twist_required')
        if abs(forward_m_s)+abs(yaw_rad_s)<1e-9:
            # A zero twist requests drive braking and keeps the old heading.
            # Deadman release separately brakes steering; no measured-pose jump.
            angles=tuple(measured)if self.previous is None else self.previous
            return BaseSetpoint(angles,(0.,0.,0.),self.aligned)
        previous=tuple(measured)if self.previous is None else self.previous
        commands=normalize_drive_speeds([wheel_command(forward_m_s,0.,yaw_rad_s,module,float(q),
            previous_steering_rad=float(old),hysteresis_rad=self.hysteresis)
            for module,q,old in zip(self.modules,measured,previous)],
            [self.wheel_limits.reference_velocity_rad_s]*3)
        angles=tuple(c.steering_rad for c in commands)
        if self.previous is None or any(abs(a-b)>self.tolerance for a,b in zip(angles,self.previous)):
            self.aligned=False
        self.previous=angles
        if all(abs(float(q)-target)<=self.tolerance for q,target in zip(measured,angles)):
            self.aligned=True
        if self.stop_policy=='rhoda_live_v1':
            # Match the SDK's non-strict swerve control: apply each drive speed
            # projected onto its currently measured wheel heading while the
            # steering joint moves toward the new command. The measured-motion
            # guard and existing joint limits remain authoritative.
            drive=tuple(c.drive_rad_s*max(0.,math.cos((float(q)-c.steering_rad)*module.steering_sign))
                for c,q,module in zip(commands,measured,self.modules))
        else:
            drive=tuple(c.drive_rad_s if self.aligned else 0. for c in commands)
        return BaseSetpoint(angles,drive,self.aligned)

    def coordinated_request(self,forward_m_s,yaw_rad_s,*,body_reference,wheel_reference,
                            measured_body,measured_wheels,root_velocity,root_acceleration):
        """Stop rolling before a heading change; finish steering before drive.

        Zero drive *targets* alone do not mean stopped wheels: their finite
        brake still rolls. This gate uses both actual motion and the current
        finite references. It grants no source lease and stores no command.
        """
        states=(body_reference,wheel_reference,measured_body,measured_wheels)
        for state,size in zip(states,(20,3,20,3)):
            if type(state)is not JointState:raise ValueError('typed_base_motion_state_required')
            for key in ('position','velocity','acceleration'):
                finite_vector(getattr(state,key),size,'base '+key)
        rv=finite_vector(root_velocity,6,'measured root velocity')
        ra=finite_vector(root_acceleration,6,'measured root acceleration')
        desired=self.request(forward_m_s,yaw_rad_s,measured_body.position[17:])
        if self.stop_policy=='rhoda_live_v1':
            # The active Rhoda path updates twist and steering together. Old
            # full-state/rolling-entry policies below still stop before steering.
            self.phase='drive'
            return BaseSetpoint(desired.steering,desired.drive_velocity,desired.aligned,False)
        reference_stopped=lambda s,ix:bool(np.max(abs(s.velocity[ix]))<1e-9 and
            np.max(abs(s.acceleration[ix]))<1e-9)
        measured_stopped=lambda s,ix:bool(np.max(abs(s.velocity[ix]))<=.002 and
            np.max(abs(s.acceleration[ix]))<=.05)
        wheels_stopped=(reference_stopped(wheel_reference,slice(None))and
            measured_stopped(measured_wheels,slice(None))and
            np.max(abs(rv))<=.002 and np.max(abs(ra))<=.05)
        if self.stop_policy in('rolling_planar_speed_v1','rhoda_aligned_v1'):
            # Arm/contact reactions need not have zero acceleration before
            # stationary rolling modules steer. This is only an entry gate;
            # complete measured2ms limits and all-body rest still bind.
            wheel_quiet=np.max(abs(measured_wheels.velocity))<=.002
            if self.stop_policy=='rhoda_aligned_v1':
                wheel_quiet=all(abs(v)*module.radius_m<=.002 for v,module in zip(measured_wheels.velocity,self.modules))
            wheels_stopped=(reference_stopped(wheel_reference,slice(None))and wheel_quiet and
                np.max(abs(rv[:2]))<=.002 and abs(rv[5])<=.002)
        heading_change=any(abs(q-target)>self.tolerance for q,target in
            zip(measured_body.position[17:],desired.steering))
        steering_stopped=(reference_stopped(body_reference,slice(17,20))and
            measured_stopped(measured_body,slice(17,20)))
        if self.stop_policy=='rhoda_aligned_v1':
            # Ordinary drive needs aligned heading, not a derivative-rest
            # certificate. Joint velocity/torque constraints remain active.
            steering_stopped=desired.aligned
        # Verify drive rest once on entry to steering. Arm-induced small root
        # accelerations after that entry cannot continually revoke/restart the
        # transition. Wheels must keep a stationary reference throughout it;
        # actual motion remains covered by every2ms dynamics guard.
        if self.phase=='drive'and heading_change:self.phase='stopping'
        if self.phase=='steering'and not reference_stopped(wheel_reference,slice(None)):
            self.phase='stopping'
        if self.phase=='stopping'and wheels_stopped:self.phase='steering'
        if self.phase=='steering'and desired.aligned and steering_stopped:self.phase='drive'
        blocked=self.phase=='stopping'
        drive=desired.drive_velocity if self.phase=='drive'and steering_stopped else(0.,0.,0.)
        return BaseSetpoint(desired.steering,drive,desired.aligned,blocked)


@dataclass(frozen=True)
class WheelPlan:
    ordinary: PolynomialTrajectory
    scheduled: PolynomialTrajectory
    limits_identity: str
    stopping_time_s: tuple
    stopping_travel_rad: tuple
    activation_key: str | None = None


class WheelPlanner:
    def __init__(self,limits):
        if type(limits) is not WheelLimits:raise ValueError('typed_finite_wheel_profile_required')
        self.limits=limits;self.generator=MotionGenerator(limits)

    def propose(self,state,velocity,ordinary_s,*,deadline_ns):
        if (type(state) is not JointState or type(ordinary_s)not in(int,float) or
                not math.isfinite(ordinary_s)or not 0<ordinary_s<=.2 or
                type(deadline_ns) is not int or deadline_ns<0):
            raise ValueError('finite_wheel_reference_and_worker_deadline_required')
        initial=JointState.create(*(finite_vector(getattr(state,k),3,k)for k in ('position','velocity','acceleration')))
        velocity=finite_vector(velocity,3,'wheel velocity target')
        if time.monotonic_ns()>=deadline_ns:return None
        if self.limits.brake_policy=='proportional_twist_v1':
            from .wheel_motion import rate_components as proportional_rate
            try:parts=proportional_rate(self.limits,initial,velocity,ordinary_s)
            except ValueError as error:
                if str(error)=='wheel_twist_change_requires_completed_stop':return None
                raise
        else:parts=rate_components(self.generator,initial,velocity,ordinary_s)
        if parts is None or time.monotonic_ns()>=deadline_ns:return None
        ordinary,path=parts
        _,_,v,a,j=path.extrema()
        p=self.limits
        if p.brake_policy=='proportional_twist_v1':
            from .wheel_motion import bounds
            stop,travel,peak=bounds(v,a,p)
        else:stop,travel,peak=brake_bounds(v,a,p.reference_acceleration,p.reference_jerk)
        if (np.any(v>p.velocity_rad_s+1e-9) or np.any(a>p.reference_acceleration_rad_s2+1e-9)or
                np.any(j>p.reference_jerk_rad_s3+1e-9)or np.any(peak>p.velocity_rad_s+1e-9)or
                np.any(stop>p.max_brake_time_s)or np.any(travel>p.max_brake_travel_rad)):
            return None
        if time.monotonic_ns()>=deadline_ns:return None
        return WheelPlan(ordinary,path,p.identity,tuple(stop),tuple(travel))
