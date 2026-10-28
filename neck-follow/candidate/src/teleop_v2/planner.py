"""Shared conservative geometric admission for ordinary paths and any brake.

The certificate covers reference geometry plus declared tracking/scene error.
It is not a proof that actuator dynamics remain inside those error bounds.
Measured dynamics qualification is separately required before G1 acceptance.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
import mujoco
import numpy as np

from .model import finite_vector
from .motion import BrakeTrajectory, NativeTrajectory, PolynomialTrajectory, brake_bounds


@dataclass(frozen=True)
class PathCertificate:
    accepted: bool
    reason: str
    intervals: int
    queries: int
    minimum_margin_m: float
    horizon_s: float
    model_identity: str
    origin_qpos: np.ndarray
    elapsed_ns: int
    backend: str = "python"
    proof_kind: str = "ordinary"


class CollisionValidator:
    brake_refinement_intervals=(.05,.02)
    def __init__(self, model, native=True):
        self.model = model
        from .distance_batch import load_if_built
        self.native = load_if_built() if native else None
        self.backend = "native-exact-mujoco-aabb" if self.native else "python"
        self.scratch = mujoco.MjData(model.mj)
        m = model.mj
        if getattr(model,'flat_floor_invariance',False):model.prove_flat_floor_invariance()
        chassis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        chassis_floor_clearance = model.profile.chassis_floor_clearance
        if "chassis_floor_clearance_m" in model.profile.raw and chassis >= 0:
            if floor < 0 or m.geom_bodyid[floor] != 0 or m.geom_type[floor] != mujoco.mjtGeom.mjGEOM_PLANE:
                raise ValueError("Chassis-floor policy requires the named world floor plane")
        excluded = {int(x) for x in m.exclude_signature}
        pairs = []
        # A nominal physical tire may have a separate conservative swept
        # cylinder for admission. The declared model supplies replacement
        # masks; ordinary/source models retain their actual contact masks.
        contype=getattr(model,'collision_contype',m.geom_contype)
        affinity=getattr(model,'collision_conaffinity',m.geom_conaffinity)
        active = [g for g in range(m.ngeom) if contype[g] or affinity[g]]
        for at, a in enumerate(active):
            b1 = int(m.geom_bodyid[a])
            w1 = int(m.body_weldid[b1])
            for b in active[at + 1:]:
                b2 = int(m.geom_bodyid[b])
                w2 = int(m.body_weldid[b2])
                if w1 == w2 or (min(b1, b2) << 16) + max(b1, b2) in excluded:
                    continue
                if w1 and w2 and (m.body_weldid[m.body_parentid[w1]] == w2 or m.body_weldid[m.body_parentid[w2]] == w1):
                    continue
                if not ((contype[a] & affinity[b]) or (contype[b] & affinity[a])):
                    continue
                names = {m.body(b1).name, m.body(b2).name}
                if (b1 == 0 and "wheel_link" in m.body(b2).name) or (b2 == 0 and "wheel_link" in m.body(b1).name):
                    continue  # Explicit intentional support contacts only.
                clearance = model.profile.raw["head_column_clearance_m"] if names == {"head_link_1", "column_outer_link_1"} else model.profile.raw["clearance_m"]
                neck_policy=model.profile.raw.get('neck_following',{})
                if neck_policy.get('head_pair_policy')=='head_neck_only_3mm_v1'and names=={'head_link_1','neck_base_link_1'}:
                    clearance=neck_policy['head_to_neck_clearance_m']
                if (a == floor and b2 == chassis) or (b == floor and b1 == chassis):
                    clearance = chassis_floor_clearance
                overrides = model.profile.raw.get("pair_clearance_overrides_m", {})
                override = overrides.get("/".join(sorted(names)))
                if override is not None:
                    if not math.isfinite(override) or override < 0 or model.profile.raw.get("qualification") != "NONCONFORMING_DIAGNOSTIC":
                        raise ValueError("Pair override requires explicitly nonconforming diagnostic profile")
                    clearance = override
                pairs.append((a, b, clearance))
        self.a = np.array([a for a, _, _ in pairs], dtype=int)
        self.b = np.array([b for _, b, _ in pairs], dtype=int)
        self.clearances = np.array([c for _, _, c in pairs])
        self.levers = np.zeros((m.ngeom, 14))
        self.joint_levers = np.zeros((m.ngeom, m.njnt))
        self.root_body = np.zeros(m.ngeom, dtype=int)
        self.radius = m.geom_rbound.copy()
        arm_map = {int(j): i for i, j in enumerate(model.arm_jids)}
        for geom in active:
            body = int(m.geom_bodyid[geom])
            distance = float(np.linalg.norm(m.geom_pos[geom]) + m.geom_rbound[geom])
            while body:
                for jid in range(int(m.body_jntadr[body]), int(m.body_jntadr[body] + m.body_jntnum[body])):
                    kind = m.jnt_type[jid]
                    bound = distance + float(np.linalg.norm(m.jnt_pos[jid]))
                    if jid in arm_map:
                        self.levers[geom, arm_map[jid]] = bound
                    if kind == mujoco.mjtJoint.mjJNT_HINGE:
                        self.joint_levers[geom, jid] = bound
                    elif kind == mujoco.mjtJoint.mjJNT_SLIDE:
                        self.joint_levers[geom, jid] = 1.
                        distance += float(max(abs(m.jnt_range[jid])))
                    elif kind == mujoco.mjtJoint.mjJNT_FREE:
                        self.root_body[geom] = body
                distance += float(np.linalg.norm(m.body_pos[body]))
                body = int(m.body_parentid[body])
            self.radius[geom] = max(self.radius[geom], distance)
        # The source rolling wheels are centred cylinders about their hinge
        # axes. Their collision sets are invariant to arbitrary roll angle.
        # Prove every precondition from the compiled model; visual meshes do
        # not participate. Steering, root motion and all arm drift remain.
        invariant = []
        for name in ("BpR", "BpL", "BpC"):
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid < 0 or m.jnt_type[jid] != mujoco.mjtJoint.mjJNT_HINGE:
                continue
            body = int(m.jnt_bodyid[jid])
            geoms = [g for g in active if m.geom_bodyid[g] == body]
            if np.any(m.body_parentid == body) or not geoms:
                continue
            axis, anchor = m.jnt_axis[jid], m.jnt_pos[jid]
            symmetric = True
            for geom in geoms:
                rotation = np.empty(9)
                mujoco.mju_quat2Mat(rotation, m.geom_quat[geom])
                centred = np.linalg.norm(np.cross(m.geom_pos[geom]-anchor, axis)) < 1e-12
                kind = int(m.geom_type[geom])
                aligned = np.linalg.norm(np.cross(rotation.reshape(3,3)[:,2], axis)) < 1e-12
                symmetric &= bool(centred and (kind == mujoco.mjtGeom.mjGEOM_SPHERE or
                    (kind in (int(mujoco.mjtGeom.mjGEOM_CYLINDER), int(mujoco.mjtGeom.mjGEOM_CAPSULE)) and aligned)))
            if symmetric:
                invariant.append(jid)
                self.joint_levers[:, jid] = 0.
        self.invariant_rotation_joints = tuple(invariant)
        self.invariant_rotation_dofs = m.jnt_dofadr[list(invariant)].copy()
        # A shared ancestor is one rigid transform of both geometries. Pair
        # distance is invariant under it, so its error cancels exactly.
        common_arm = (self.levers[self.a] > 0) & (self.levers[self.b] > 0)
        self.pair_levers = np.where(common_arm, 0., self.levers[self.a] + self.levers[self.b])
        common_joint = (self.joint_levers[self.a] > 0) & (self.joint_levers[self.b] > 0)
        pair_joint = np.where(common_joint, 0., self.joint_levers[self.a] + self.joint_levers[self.b])
        pair_joint[:, model.arm_jids] = 0
        different_root = self.root_body[self.a] != self.root_body[self.b]
        p = model.profile.raw
        # Bounds for translation, base rotation and held non-arm scalar drift.
        self.scene_error = (different_root * (2 * p["scene_translation_error_m"] + (self.radius[self.a] + self.radius[self.b]) * p["scene_rotation_error_rad"])
                            + pair_joint @ getattr(model,'joint_geometry_error',np.full(m.njnt,p['scene_rotation_error_rad'])))
        self.planes = (m.geom_type[self.a] == mujoco.mjtGeom.mjGEOM_PLANE) | (m.geom_type[self.b] == mujoco.mjtGeom.mjGEOM_PLANE)
        self.neck_geometry=None
        if model.profile.raw.get('neck_following') is not None:
            from .neck_geometry import NeckPolicy,NeckGeometry
            self.neck_geometry=NeckGeometry(self,NeckPolicy.from_profile(model.profile))
        self.scene_native=self.native if getattr(model,'flat_floor_invariance',False)else None
        if self.scene_native is not None:
            skip=set(model.dof_ids)|set(self.invariant_rotation_dofs)
            if self.neck_geometry is not None:skip.update(self.neck_geometry.dofs)
            joints=[j for j in range(m.njnt)if int(m.jnt_type[j])in(int(mujoco.mjtJoint.mjJNT_HINGE),int(mujoco.mjtJoint.mjJNT_SLIDE))and m.jnt_dofadr[j]not in skip]
            self.scene_held_qids=m.jnt_qposadr[joints].copy();self.scene_held_bounds=model.held_drift_bounds[m.jnt_dofadr[joints]].copy()
            self.scene_no_ids=np.empty(0,dtype=np.int64);self.scene_no_reference=np.empty(0)
            constants=(p['scene_translation_error_m'],p['scene_rotation_error_rad'],p['tracking_error_rad'])
            self.scene_static_check=self.scene_native.prepare_floor_scene_guard(m.nq,self.scene_held_qids,self.scene_held_bounds,self.scene_no_ids,*constants)
            self.scene_arm_check=self.scene_native.prepare_floor_scene_guard(m.nq,self.scene_held_qids,self.scene_held_bounds,model.qpos_ids,*constants)

    def scene_native_valid(self,origin,qpos,tracked=None,reference=None):
        if tracked is None and reference is None:return self.scene_static_check(origin,qpos,self.scene_no_reference)
        if tracked is self.model.qpos_ids:return self.scene_arm_check(origin,qpos,reference)
        p=self.model.profile.raw
        return self.scene_native.floor_scene_guard(origin,qpos,self.scene_held_qids,self.scene_held_bounds,
            self.scene_no_ids if tracked is None else tracked,self.scene_no_reference if reference is None else reference,
            p['scene_translation_error_m'],p['scene_rotation_error_rad'],p['tracking_error_rad'])

    def _clearance(self, qpos, arm_position, radius):
        m = self.model.mj
        self.scratch.qpos[:] = qpos
        if self.neck_geometry is not None:
            self.scratch.qpos[self.neck_geometry.qids]=self.neck_geometry.policy.centre
        self.scratch.qpos[self.model.qpos_ids] = arm_position
        mujoco.mj_kinematics(m, self.scratch)
        if self.native is not None:
            result=self.native.enclosure(m, self.scratch, self.a, self.b, self.clearances, self.scene_error, self.pair_levers, radius)
            if not result[0]and self.neck_geometry is not None:return self.neck_geometry.refine_arm_box(qpos,arm_position,radius)
            return result
        required = self.clearances + self.pair_levers @ radius + self.scene_error
        centres = self.scratch.geom_xpos
        sphere_lower = np.linalg.norm(centres[self.a] - centres[self.b], axis=1) - m.geom_rbound[self.a] - m.geom_rbound[self.b]
        candidates = np.flatnonzero(self.planes | (sphere_lower <= required))
        minimum = math.inf
        for index in candidates:
            distance = mujoco.mj_geomDistance(m, self.scratch, int(self.a[index]), int(self.b[index]), float(required[index]) + 1e-8, None)
            margin = distance - required[index]
            if not math.isfinite(distance):
                return False, -math.inf, len(candidates)
            minimum = min(minimum, margin)
            if margin < 0:
                return False, minimum, len(candidates)
        return True, minimum, len(candidates)

    def static_clearance(self, qpos):
        qpos = finite_vector(qpos, self.model.mj.nq)
        own=self._clearance(qpos, qpos[self.model.qpos_ids], np.zeros(len(self.model.profile.names)))
        if self.neck_geometry is None:return own
        head=self.neck_geometry.clearance(qpos,qpos[self.neck_geometry.qids],np.zeros(2))
        return bool(own[0]and head[0]and self.neck_geometry.contains(qpos)),min(own[1],head[1]),own[2]+head[2]

    def validate(self, path, origin_qpos, horizon_s=None, deadline_ns=None):
        """Certify at most the finite ordinary pursuit horizon and any brake."""
        return self._validate(path, origin_qpos, horizon_s, deadline_ns, self.model.profile.raw["max_candidate_s"], "ordinary")

    def validate_scheduled(self, path, origin_qpos, deadline_ns=None):
        """Certify both authorized forecasts through their scheduled rest.

        The caller truncates each ordinary path at its own source deadline and
        appends its brake. The longer geometric horizon grants no new pursuit
        authority. This also preserves proof for an arm whose expiry is later.
        """
        maximum = self.model.profile.raw["max_candidate_s"] + self.model.profile.raw["max_brake_s"]
        endpoint = path.sample(path.duration)
        if np.any(abs(endpoint.velocity) > 1e-9) or np.any(abs(endpoint.acceleration) > 1e-9):
            raise ValueError("Scheduled forecast must end at rest")
        return self._validate(path, origin_qpos, path.duration, deadline_ns, maximum, "scheduled")

    def _validate(self, path, origin_qpos, horizon_s, deadline_ns, maximum_horizon, proof_kind):
        started = time.monotonic_ns()
        if self.neck_geometry is not None:self.neck_geometry.deadline_ns=deadline_ns
        p = self.model.profile
        origin = finite_vector(origin_qpos, self.model.mj.nq)
        if self.neck_geometry is not None and not self.neck_geometry.contains(origin):
            return PathCertificate(False,'neck_operating_box',0,0,-math.inf,0.,self.model.identity,origin.copy(),time.monotonic_ns()-started,self.backend,proof_kind)
        if isinstance(path, (NativeTrajectory, BrakeTrajectory)):
            path = path.export()
        if not isinstance(path, PolynomialTrajectory) or len(path.axes) != len(self.model.profile.names):
            raise ValueError("Admission requires qualified immutable polynomial path")
        horizon = min(path.duration, p.raw["max_candidate_s"] if horizon_s is None else horizon_s)
        if not math.isfinite(horizon) or horizon < 0 or horizon > maximum_horizon:
            raise ValueError("Invalid finite admission horizon")
        pending = [(0., horizon)]
        checked = queries = 0
        minimum = math.inf
        reason = "certified_reference_and_brake_enclosure"
        accepted = True
        vmax = p.motion_velocity
        amax = p.reference_acceleration
        jmax = p.reference_jerk
        _, _, actual_v, actual_a, actual_j = path.extrema()
        if np.any(actual_v > vmax + 1e-9) or np.any(actual_a > amax + 1e-9) or np.any(actual_j > jmax + 1e-9):
            return PathCertificate(False, "reference_derivative_limit", 0, 0, -math.inf, horizon, self.model.identity, origin, time.monotonic_ns() - started, self.backend, proof_kind)
        def signed_enclosure(intervals):
            nonlocal checked,queries,minimum,reason
            from .brake_enclosure import cartesian_enclosure
            for interval_s in intervals:
                try:
                    low,high,stop_time,travel,peak=cartesian_enclosure(path,horizon,p,
                        interval_s=interval_s,deadline_ns=deadline_ns)
                except TimeoutError:
                    reason='validation_deadline';break
                except ValueError as error:
                    reason=str(error);break
                # Union all reference/stop positions over the ENTIRE horizon
                # before this one full Cartesian geometric query. This keeps
                # an earlier stopped arm paired with a later continuing arm.
                centre=(low+high)/2
                radius=(high-low)/2+p.tracking_error
                bounds_ok=(np.all(centre-radius>=p.lower) and np.all(centre+radius<=p.upper) and
                    np.all(peak<=vmax) and np.all(stop_time<=p.max_brake_time) and
                    np.all(travel<=p.max_brake_travel))
                clear,margin,count=self._clearance(origin,centre,radius) if bounds_ok else (False,-math.inf,0)
                checked+=max(1,math.ceil(horizon/interval_s));queries+=count
                finished=time.monotonic_ns()
                if deadline_ns is not None and finished>=deadline_ns:
                    reason='validation_deadline';break
                if clear:
                    return PathCertificate(True,'certified_signed_interval_cartesian_brake_enclosure',
                        checked,queries,margin,horizon,self.model.identity,origin.copy(),
                        finished-started,self.backend+'/signed-interval-cartesian-v2',proof_kind)
                reason='joint_or_brake_envelope' if not bounds_ok else 'collision_enclosure'
                minimum=min(minimum,margin)
            return None
        # Static startup/Enable/passive-hold proofs keep their original cheap
        # absolute query. Extrema cover the entire polynomial, including turns.
        moving=any(np.any(x!=0.)for x in(actual_v,actual_a,actual_j))
        if moving and p.raw.get('brake_enclosure_policy')=='absolute_then_signed_cartesian_v2':
            preflight=signed_enclosure(getattr(self,'brake_preflight_intervals',()))
            if preflight is not None:return preflight
            if reason=='validation_deadline':
                return PathCertificate(False,reason,checked,queries,minimum,horizon,self.model.identity,
                    origin.copy(),time.monotonic_ns()-started,self.backend,proof_kind)
            reason='certified_reference_and_brake_enclosure'
        while pending:
            if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
                accepted, reason = False, "validation_deadline"
                break
            start, end = pending.pop()
            middle = (start + end) / 2
            centre = path.sample(middle).position
            checked += 1
            low, high, vbound, abound, _ = path.extrema(start, end)
            stop_time, travel, peak = brake_bounds(vbound, abound, amax, jmax)
            # Exact polynomial extrema enclose every ordinary position; the
            # analytic stop policy bounds every interruption state in the box.
            radius = np.maximum(centre - low, high - centre) + travel + p.tracking_error
            bounds_ok = (np.all(centre - radius >= p.lower) and np.all(centre + radius <= p.upper)
                         and np.all(peak <= vmax) and np.all(stop_time <= p.max_brake_time)
                         and np.all(travel <= p.max_brake_travel))
            clear, margin, count = self._clearance(origin, centre, radius) if bounds_ok else (False, -math.inf, 0)
            queries += count
            if clear:
                minimum = min(minimum, margin)
                continue
            # Independent arms can stop at different times. A union of small
            # time-local boxes would miss an earlier stopped arm paired with a
            # later continuing arm. Require the full Cartesian horizon box;
            # do not turn a failed full enclosure into accepted subdivisions.
            accepted, reason = False, "joint_or_brake_envelope" if not bounds_ok else "collision_enclosure"
            minimum = min(minimum, margin)
            break
        if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
            accepted, reason = False, "validation_deadline"
        if (not accepted and reason in ('joint_or_brake_envelope','collision_enclosure') and
                p.raw.get('brake_enclosure_policy')=='absolute_then_signed_cartesian_v2'):
            refined=signed_enclosure(self.brake_refinement_intervals)
            if refined is not None:return refined
        return PathCertificate(accepted, reason, checked, queries, minimum, horizon, self.model.identity, origin.copy(), time.monotonic_ns() - started, self.backend, proof_kind)

    def drift_valid(self, certificate, qpos, arm_reference):
        if not certificate.accepted or certificate.model_identity != self.model.identity:
            return False
        if getattr(self,'scene_native',None)is not None:
            if self.neck_geometry is not None and not self.neck_geometry.contains(qpos):return False
            return self.scene_native_valid(certificate.origin_qpos,qpos,self.model.qpos_ids,arm_reference)
        qpos = finite_vector(qpos, self.model.mj.nq)
        reference = finite_vector(arm_reference, len(self.model.profile.names))
        if np.any(np.abs(qpos[self.model.qpos_ids] - reference) > self.model.profile.raw["tracking_error_rad"]):
            return False
        delta = np.zeros(self.model.mj.nv)
        mujoco.mj_differentiatePos(self.model.mj, delta, 1., certificate.origin_qpos, qpos)
        delta[self.model.dof_ids] = 0
        delta[self.invariant_rotation_dofs] = 0
        if getattr(self,'neck_geometry',None) is not None:
            if not self.neck_geometry.contains(qpos):return False
            delta[self.neck_geometry.dofs]=0
        # The free base has xyz followed by rotational tangent coordinates.
        root_check=getattr(self.model,'root_scene_drift_valid',None)
        if root_check is not None:
            root_ok=root_check(certificate.origin_qpos,qpos,delta)
        else:root_ok=np.linalg.norm(delta[:3])<=self.model.profile.raw['scene_translation_error_m']and np.linalg.norm(delta[3:6])<=self.model.profile.raw['scene_rotation_error_rad']
        if not root_ok:
            return False
        limits=getattr(self.model,'held_drift_bounds',None)
        return bool(np.all(np.abs(delta[6:]) <= (self.model.profile.raw['scene_rotation_error_rad']if limits is None else limits[6:])))
