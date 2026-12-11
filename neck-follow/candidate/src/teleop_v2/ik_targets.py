"""Bounded IK-only target adapter: no trajectory, certification or actuation."""
import mujoco
import numpy as np
import pinocchio as pin
from .model import ArmIK, finite_vector
from .planner import CollisionValidator
from .mapping import quaternion_matrix
from .body_groups import INDICES
from .contact_policy import (
    directional_practice_enabled, hand_floor_enabled, retained_collision_pairs, retained_practice_pairs, robot_self_pairs,
)

class ArmTargetCollision:
    """Current modeled endpoint pairs only; no path or motion certificate."""
    def __init__(self, model, *, allow_hand_floor_contact=False):
        geometry = CollisionValidator(model)
        if geometry.native is None or geometry.neck_geometry is None:
            raise ValueError("modeled_arm_target_backend_unavailable")
        neck = geometry.neck_geometry
        self.model = model
        self.native = geometry.native
        self.first = np.ascontiguousarray(np.r_[geometry.a, neck.a], dtype=np.int64)
        self.second = np.ascontiguousarray(np.r_[geometry.b, neck.b], dtype=np.int64)
        self.thresholds = np.ascontiguousarray(np.r_[geometry.clearances, neck.clearances])
        keep = retained_collision_pairs(model.mj, self.first, self.second,
            allow_hand_floor_contact=allow_hand_floor_contact)
        keep &= retained_practice_pairs(model.mj, self.first, self.second)
        if directional_practice_enabled(model):
            keep &= robot_self_pairs(model.mj, self.first, self.second)
        self.first, self.second, self.thresholds = (np.ascontiguousarray(x[keep])
            for x in (self.first, self.second, self.thresholds))
        self.data = mujoco.MjData(model.mj)

    def __call__(self, qpos, positions):
        q = finite_vector(qpos, self.model.mj.nq, "arm endpoint origin")
        if abs(float(q[3:7] @ q[3:7]) - 1) > 1e-8:
            raise ValueError("invalid_arm_endpoint_root")
        q[self.model.qpos_ids] = finite_vector(positions, 14, "arm endpoint joints")
        self.data.qpos[:] = q
        mujoco.mj_kinematics(self.model.mj, self.data)
        failed, margin, queries, breach = self.native.partition(
            self.model.mj, self.data, self.first, self.second, self.thresholds, self.thresholds)
        failed = np.asarray(failed)
        if (type(breach) is not bool or type(queries) is not int or not 0 <= queries <= len(self.first) or
                np.isnan(margin) or (not np.isfinite(margin) and not (margin == float("inf") and queries == 0)) or
                failed.ndim != 1 or failed.dtype.kind not in "iu" or
                (breach and (len(failed) != 1 or not margin < 0 or not 0 <= int(failed[0]) < len(self.first))) or
                (not breach and (len(failed) != 0 or margin < 0))):
            raise ValueError("invalid_arm_endpoint_collision_result")
        return not breach


def ik_target_factory(configuration,channel,position_fallback=False):
    if channel not in("left","right"):raise ValueError("independent_ik_arm_required")
    plant=configuration.plant();model=plant.model
    directional = directional_practice_enabled(model)
    ik=ArmIK(model, position_validator=ArmTargetCollision(model,
        allow_hand_floor_contact=hand_floor_enabled(configuration)), posture_preference=True)
    recovery_ik=ArmIK(model)
    def compute(payload):
        intent=payload["intent"]
        if intent.channel!=channel or payload["configuration"]!=configuration.identity:return dict(accepted=False,reason="ik_target_identity")
        recovery=payload.get("collision_recovery",False)
        if type(recovery) is not bool:return dict(accepted=False,reason="ik_target_recovery_policy")
        transform=pin.SE3(quaternion_matrix(intent.goal.orientation),np.asarray(intent.goal.position))
        # Only the owner may authorize this mode; it grants no worker authority.
        solver=recovery_ik if recovery else ik
        solved=solver.solve(payload["qpos"],{channel:transform},active_sides=(channel,),deadline_ns=payload["deadline_ns"])
        used_fallback=False
        if directional and not recovery and solved.reason == 'modeled_collision_target':
            # The native practice guard checks each next reference. A distant
            # blocked endpoint can still have a useful, clear prefix.
            solver = recovery_ik
            solved=solver.solve(payload["qpos"],{channel:transform},active_sides=(channel,),deadline_ns=payload["deadline_ns"])
        if position_fallback and not recovery and solved.reason=='unreachable_or_iteration_limit':
            # A constrained wrist orientation can fail even when the wrist point is reachable.
            # Use the same deadline and endpoint collision check for the position solve.
            solved=solver.solve(payload["qpos"],{channel:transform},active_sides=(channel,),
                                deadline_ns=payload["deadline_ns"],position_only=True)
            used_fallback=solved.converged
        if not solved.converged:return dict(accepted=False,reason="ik:"+solved.reason)
        return dict(accepted=True,target=tuple(float(x)for x in solved.positions[INDICES[channel]]),configuration=configuration.identity,model=model.identity,
                    **({'reason':'ik:position_fallback'} if used_fallback else {}))
    return compute
