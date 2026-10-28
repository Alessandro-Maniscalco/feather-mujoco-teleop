"""Sole MuJoCo actuator adapter. qpos writes occur only in initialization."""
from __future__ import annotations

from dataclasses import dataclass
import time,math
import mujoco
import numpy as np

from .model import RobotModel, SIDES, finite_vector
from .motion import JointState


@dataclass(frozen=True)
class Observation:
    sample_ns: int
    simulation_time_s: float
    revision: int
    model_identity: str
    qpos: np.ndarray
    qvel: np.ndarray
    qacc: np.ndarray
    actuator_force: np.ndarray
    arm_position: np.ndarray
    arm_velocity: np.ndarray
    arm_acceleration: np.ndarray
    wrists: dict
    arm_effort: np.ndarray
    base_position: np.ndarray
    base_rotation: np.ndarray

    def wrist_in_base(self, side):
        """Transform this acquisition's measured world TCP into its base."""
        position, rotation = self.wrists[side]
        return (self.base_rotation.T @ (position - self.base_position),
                self.base_rotation.T @ rotation)


class MujocoPlant:
    def __init__(self, model=None, initial_arm=None, initial_qpos=None):
        self.model = model or RobotModel()
        m = self.model.mj
        self.data = mujoco.MjData(m)
        # This is the declared initial condition, not a commanded home movement.
        self.data.joint("TwC").qpos[0] = -.30
        initial = np.array([-.4, .2, 0., -1.4, 0., 0., 0., .4, -.2, 0., 1.4, 0., 0., 0.]) if initial_arm is None else finite_vector(initial_arm, 14)
        if np.any(initial < self.model.profile.lower) or np.any(initial > self.model.profile.upper):
            raise ValueError("Initial arm state outside reserve")
        self.data.qpos[self.model.qpos_ids] = initial
        if initial_qpos is not None:
            if initial_arm is not None:
                raise ValueError("Choose one explicit initial condition")
            self.data.qpos[:] = finite_vector(initial_qpos, m.nq, "initial scene configuration")
            if np.any(self.data.qpos[self.model.qpos_ids] < self.model.profile.lower) or np.any(self.data.qpos[self.model.qpos_ids] > self.model.profile.upper):
                raise ValueError("Initial scene outside arm reserve")
        self.position_actuators = np.array([i for i in range(m.nu) if not m.actuator(i).name.endswith("_velocity")])
        self.position_joint_ids = m.actuator_trnid[self.position_actuators, 0]
        self.position_qpos = m.jnt_qposadr[self.position_joint_ids]
        self.position_dofs = m.jnt_dofadr[self.position_joint_ids]
        held_policy=self.model.profile.raw.get('held_servo_feedforward')
        if held_policy not in (None,'inertia_coupling_v1'):raise ValueError('explicit_held_servo_feedforward_required')
        self.held_feedforward=held_policy is not None
        controlled=set(self.model.actuator_ids)|{m.actuator(n+'_position').id for n in ('NwC','NpC')}
        self.held_actuators=np.array([i for i in self.position_actuators if i not in controlled],dtype=int)
        self.held_dofs=m.jnt_dofadr[m.actuator_trnid[self.held_actuators,0]]
        self.held_gains=m.actuator_gainprm[self.held_actuators,0].copy()
        # Model and profile identity are fixed for this owner. Cache only
        # immutable constants; every observation still refreshes dynamics so
        # fixture writes to public MjData cannot leave stale qacc or effort.
        self.site_ids = tuple((side, m.site("hand_" + side + "_tcp").id) for side in SIDES)
        self.base_body_id = m.body("base_link").id
        self.position_gains = m.actuator_gainprm[self.position_actuators, 0].copy()
        self.velocity_feedforward = (-m.actuator_biasprm[self.model.actuator_ids, 2]
                                     / m.actuator_gainprm[self.model.actuator_ids, 0])
        self.control_lower = m.actuator_ctrlrange[:, 0].copy()
        self.control_upper = m.actuator_ctrlrange[:, 1].copy()
        self.arm_lower = self.model.profile.lower
        self.arm_upper = self.model.profile.upper
        self.arm_velocity_limit = self.model.profile.values("velocity_rad_s")
        self.arm_acceleration_limit = self.model.profile.values("acceleration_rad_s2")
        self.arm_effort_limit = self.model.profile.values("effort_nm")
        self.force_limited = m.actuator_forcelimited.astype(bool)
        self.source_force_caps = np.max(np.abs(m.actuator_forcerange[self.force_limited]), axis=1)
        self.hold = np.zeros(m.nu)
        self.hold[self.position_actuators] = self.data.qpos[self.position_qpos]
        self.data.ctrl[:] = self.hold
        self.revision = 0
        mujoco.mj_forward(m, self.data)
        self.neck_geometry=None;self.neck_reference=None
        self.arm_feedforward=self.model.profile.raw.get('arm_servo_feedforward')=='inertia_passive_velocity_v1'
        self.arm_gains=m.actuator_gainprm[self.model.actuator_ids,0].copy();self.arm_passive=m.dof_damping[self.model.dof_ids].copy()
        self.neck_mass=np.empty((m.nv,m.nv));self.desired_acceleration=np.zeros(m.nv)
        from .plant_pipeline import POLICY,ObservedStageReuse
        pipeline=self.model.profile.raw.get('physics_observation_pipeline')
        if 'physics_observation_pipeline'in self.model.profile.raw and pipeline!=POLICY:
            raise ValueError('explicit_physics_observation_pipeline_required')
        self.observed_stages=ObservedStageReuse(m)if pipeline==POLICY else None

    def configure_neck(self,geometry):
        if self.neck_geometry is not None:raise RuntimeError('neck_adapter_already_configured')
        self.neck_geometry=geometry
        m=self.model.mj;ids=geometry.actuators
        self.neck_gains=m.actuator_gainprm[ids,0].copy()
        self.neck_velocity_feedforward=-m.actuator_biasprm[ids,2]/self.neck_gains
        self.neck_passive_damping=m.dof_damping[geometry.dofs].copy()
        p=geometry.policy.profile
        self.neck_limits=tuple(zip(p.lower.tolist(),p.upper.tolist(),p.values('velocity_rad_s').tolist(),p.values('acceleration_rad_s2').tolist()))

    def observe(self, now_ns=None):
        m = self.model.mj
        # mj_step integrates qpos after its last kinematic evaluation. Refresh
        # the owner data so qpos, wrist FK, acceleration and force share this
        # observation's state, rather than pairing post-step q with old FK.
        mujoco.mj_forward(m, self.data)
        if self.observed_stages is not None:self.observed_stages.capture_after_full_forward(self.data)
        wrists = {}
        for side, site in self.site_ids:
            wrists[side] = (self.data.site_xpos[site].copy(), self.data.site_xmat[site].reshape(3, 3).copy())
        return Observation(time.monotonic_ns() if now_ns is None else now_ns, float(self.data.time), self.revision, self.model.identity, self.data.qpos.copy(), self.data.qvel.copy(), self.data.qacc.copy(), self.data.actuator_force.copy(), self.data.qpos[self.model.qpos_ids].copy(), self.data.qvel[self.model.dof_ids].copy(), self.data.qacc[self.model.dof_ids].copy(), wrists, self.data.qfrc_actuator[self.model.dof_ids].copy(), self.data.xpos[self.base_body_id].copy(), self.data.xmat[self.base_body_id].reshape(3, 3).copy())

    def step(self, reference, steps=1):
        if type(steps) is not int or steps < 1:
            raise ValueError("Invalid physics steps")
        velocity = np.zeros(14)
        acceleration=np.zeros(14)
        if isinstance(reference, JointState):
            acceleration=finite_vector(reference.acceleration,14,'actuator reference acceleration')
            velocity = finite_vector(reference.velocity, 14, "actuator reference velocity")
            if np.any(abs(velocity) > self.arm_velocity_limit):
                raise ValueError("Actuator reference velocity exceeds profile")
            reference = reference.position
        reference = finite_vector(reference, 14, "actuator reference")
        if np.any(reference < self.arm_lower) or np.any(reference > self.arm_upper):
            raise ValueError("Actuator reference outside internal reserve")
        m = self.model.mj
        self.hold[self.model.actuator_ids] = reference
        for _ in range(steps):
            self.data.ctrl[:] = self.hold
            # Same declared source simulation gravity/bias assistance. No new
            # torque source, no torso brace, no new weld, no contact suppression.
            residual_bias = self.data.qfrc_bias[self.position_dofs] - self.data.qfrc_gravcomp[self.position_dofs]
            self.data.ctrl[self.position_actuators] += residual_bias / self.position_gains
            # Source servo law is kp*(ctrl-q)-kv*qdot. Reference velocity
            # feedforward cancels the damping at the requested velocity using
            # unchanged gains, force caps and inertias. Position-only callers
            # retain the old zero-reference-velocity behavior for comparison.
            ids = self.model.actuator_ids
            self.data.ctrl[ids] += self.velocity_feedforward * velocity
            if self.arm_feedforward or self.neck_reference is not None or self.held_feedforward:
                self.desired_acceleration.fill(0);self.desired_acceleration[self.model.dof_ids]=acceleration
                if self.neck_reference is not None:self.desired_acceleration[self.neck_geometry.dofs]=self.neck_reference.acceleration
                mujoco.mj_fullM(m,self.data,self.neck_mass)
            if self.held_feedforward:
                # Held joints have zero desired acceleration, but the full
                # inertia matrix couples moving arms/head into their servos.
                # Apply through unchanged source position actuators/caps.
                self.data.ctrl[self.held_actuators]+=(self.neck_mass[self.held_dofs]@self.desired_acceleration)/self.held_gains
            if self.arm_feedforward:
                ff=self.neck_mass[self.model.dof_ids]@self.desired_acceleration+self.arm_passive*velocity
                self.data.ctrl[ids]+=ff/self.arm_gains
            if self.neck_reference is not None:
                g=self.neck_geometry;n=self.neck_reference
                if any(not isinstance(x,np.ndarray)or x.shape!=(2,)for x in (n.position,n.velocity,n.acceleration)):
                    raise ValueError('exact_two_axis_neck_reference_required')
                if any(not all(math.isfinite(x)for x in (q,v,a))or q<lo or q>hi or abs(v)>vm+1e-9 or abs(a)>am+1e-9
                       for q,v,a,(lo,hi,vm,am)in zip(n.position.tolist(),n.velocity.tolist(),n.acceleration.tolist(),self.neck_limits)):
                    raise ValueError('neck_reference_outside_profile')
                ff=self.neck_mass[g.dofs]@self.desired_acceleration+self.neck_passive_damping*n.velocity
                # The original bias/gravity assistance above already acts on
                # these position servos. Only feedforward is added here.
                self.data.ctrl[g.actuators]+=(n.position-self.hold[g.actuators])+self.neck_velocity_feedforward*n.velocity+ff/self.neck_gains
            np.clip(self.data.ctrl, self.control_lower, self.control_upper, out=self.data.ctrl)
            if self.observed_stages is None:mujoco.mj_step(m, self.data)
            else:self.observed_stages.advance(self.data)
            self.revision += 1
            if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
                raise RuntimeError("Nonfinite measured plant")
        return self.observe()

    def measured_constraints(self):
        obs = self.observe()
        return self.measurement_constraints(obs.arm_position, obs.arm_velocity, obs.arm_acceleration,
                                            obs.actuator_force, obs.arm_effort)

    def measurement_constraints(self, position, velocity, acceleration, actuator_force, joint_effort):
        """Check recorded measured fields against this model's fixed limits.

        This performs no acquisition, dynamics refresh or authority decision.
        The caller retains the measurement's original identity/time. The live
        measured_constraints() API still acquires a fresh observation.
        """
        position,velocity,acceleration,actuator_force,joint_effort = (
            np.asarray(value,dtype=float) for value in
            (position,velocity,acceleration,actuator_force,joint_effort))
        if (any(value.shape!=(14,) for value in (position,velocity,acceleration,joint_effort))
                or actuator_force.shape!=self.force_limited.shape):
            raise ValueError("exact measured field dimensions required")
        return {
            "joint_reserve": bool(np.all(position >= self.arm_lower) and np.all(position <= self.arm_upper)),
            "velocity": bool(np.all(np.abs(velocity) <= self.arm_velocity_limit + 1e-8)),
            "acceleration": bool(np.all(np.abs(acceleration) <= self.arm_acceleration_limit + 1e-8)),
            "source_effort": bool(np.all(np.abs(actuator_force[self.force_limited]) <= self.source_force_caps + 1e-8)),
            "joint_effort": bool(np.all(np.abs(joint_effort) <= self.arm_effort_limit + 1e-8)),
        }
