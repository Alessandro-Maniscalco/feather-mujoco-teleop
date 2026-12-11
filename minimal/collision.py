"""Bounded modeled snapshots, never a swept-path or stopping certificate.

Pairs reuse the selected collision masks, weld/parent/exclude adjacency rules,
intentional wheel/world support exclusions and four named threshold policies.
The owner checks measured full qpos. The optional reference snapshot is a
kinematic diagnostic only. No uncertainty or future separation is certified. Native broadphase only excludes pairs whose AABBs prove them distant.
"""
from dataclasses import dataclass
import time
import mujoco
import numpy as np
from teleop_v2.planner import CollisionValidator
from teleop_v2.contact_policy import (
    directional_practice_enabled, retained_collision_pairs, retained_practice_pairs, robot_self_pairs,
)


@dataclass(frozen=True)
class CollisionResult:
    accepted: bool
    reason: str
    snapshot: str
    pair: tuple | None = None
    margin_m: float | None = None
    elapsed_ns: int = 0
    queries: int = 0


class ModeledCollision:
    """One caller, private scratch data; fixed pair count, no planner/process."""
    def __init__(self, model, qids, *, allow_hand_floor_contact=False):
        v=CollisionValidator(model)
        if v.native is None or v.neck_geometry is None:
            raise ValueError("modeled_collision_backend_unavailable")
        neck=v.neck_geometry
        self.model=model.mj; self.native=v.native
        self.first=np.ascontiguousarray(np.r_[v.a,neck.a],dtype=np.int64)
        self.second=np.ascontiguousarray(np.r_[v.b,neck.b],dtype=np.int64)
        self.thresholds=np.ascontiguousarray(np.r_[v.clearances,neck.clearances])
        self.qids=np.array(qids,dtype=int,copy=True)
        if (self.qids.shape!=(20,) or len(set(self.qids))!=20 or
                not 0<len(self.first)<=100_000 or len(set(zip(self.first,self.second)))!=len(self.first)):
            raise ValueError("bounded_modeled_collision_constants_required")
        if not set(np.unique(self.thresholds)) <= {.004,.0003,.001,.003}:
            raise ValueError("selected_collision_thresholds_required")
        # Keep the park endpoint floor policy independent of ordinary contact
        # exceptions. These are the original selected moving-body/floor pairs.
        floor=self.model.geom("floor").id
        lift=self.model.joint("TwC").id
        moving=set()
        for body in range(self.model.nbody):
            ancestor=body
            while ancestor and ancestor!=int(self.model.jnt_bodyid[lift]):
                ancestor=int(self.model.body_parentid[ancestor])
            if ancestor:moving.add(body)
        floor_pairs=[(int(a),int(b),float(t)) for a,b,t in zip(self.first,self.second,self.thresholds)
            if floor in (a,b) and int(self.model.geom_bodyid[b if a==floor else a]) in moving]
        if not floor_pairs or any(t!=.004 for _,_,t in floor_pairs):
            raise ValueError("declared_park_floor_pairs_required")
        self.park_floor_pairs=tuple(floor_pairs)
        keep=retained_collision_pairs(self.model,self.first,self.second,
            allow_hand_floor_contact=allow_hand_floor_contact)
        self.park_hand_floor_pairs=tuple(np.ascontiguousarray(x[~keep])
            for x in (self.first,self.second,self.thresholds))
        keep &= retained_practice_pairs(self.model, self.first, self.second)
        if directional_practice_enabled(model):
            keep &= robot_self_pairs(self.model, self.first, self.second)
        self.first,self.second,self.thresholds=(np.ascontiguousarray(x[keep])
            for x in (self.first,self.second,self.thresholds))
        self.data=mujoco.MjData(self.model)
        for a in (self.first,self.second,self.thresholds,self.qids):a.flags.writeable=False
        self.declaration=dict(pairs=len(self.first),hand_floor_contact=allow_hand_floor_contact,park_floor_pairs=len(self.park_floor_pairs),cadence="startup and Enable/park point admission; newest measured full state nominally every40ms, latest-state original120ms coverage",
            thresholds_m={str(x):int(np.count_nonzero(self.thresholds==x)) for x in np.unique(self.thresholds)},
            exclusions="selected masks; same weld; explicit body exclusions; direct welded-parent adjacency; intentional world/wheel support contacts",
            scope="modeled snapshots at measured root/wheel pose; no sweep, uncertainty envelope, or collision-free braking guarantee",
            timing_scope="elapsed time reported under owner timing; synchronous native call is not preemptible; final original freshness fences follow it")

    def park_floor_height(self,qpos,park_position):
        """Down-arm endpoint at measured root/lift; no trajectory certificate."""
        q=np.asarray(qpos,dtype=float);park=np.asarray(park_position,dtype=float)
        m=self.model;lift=m.joint("TwC").id;floor=m.geom("floor").id
        if (q.shape!=(m.nq,) or park.shape!=(20,) or not np.isfinite(q).all()
                or not np.isfinite(park).all() or abs(float(q[3:7]@q[3:7])-1)>1e-8
                or m.jnt_type[lift]!=mujoco.mjtJoint.mjJNT_SLIDE
                or int(m.jnt_qposadr[lift])!=self.qids[16]
                or m.geom_type[floor]!=mujoco.mjtGeom.mjGEOM_PLANE
                or m.geom_bodyid[floor]!=0):
            raise ValueError("invalid_park_floor_geometry")
        d=self.data
        d.qpos[:]=q;d.qpos[self.qids[:16]]=park[:16]
        mujoco.mj_kinematics(m,d)
        normal=d.geom_xmat[floor].reshape(3,3)[:,2].copy()
        height=float(q[self.qids[16]])
        margins=[(float(mujoco.mj_geomDistance(m,d,a,b,10.,None))-threshold,(a,b))
            for a,b,threshold in self.park_floor_pairs]
        margin,pair=min(margins)
        before=d.geom_xpos[pair[1] if pair[0]==floor else pair[0]].copy()
        d.qpos[self.qids[16]]+=1.
        mujoco.mj_kinematics(m,d)
        vertical=float(normal@(d.geom_xpos[pair[1] if pair[0]==floor else pair[0]]-before))
        if not np.isfinite(margin) or not np.isfinite(vertical) or vertical<=0:
            raise ValueError("invalid_park_lift_floor_direction")
        minimum=height-margin/vertical
        endpoint_clear=float(park[16])>=minimum
        reason=("park_endpoint_floor_blocked" if not endpoint_clear else
            "park_torso_too_low" if margin<0. else "clear")
        return dict(accepted=margin>=0. and endpoint_clear,reason=reason,
            measured_torso_m=height,minimum_torso_m=minimum,park_torso_m=float(park[16]),margin_m=margin,
            threshold_m=.004,pair=pair,lift_vertical_scale=vertical)

    def _snapshot(self,qpos,label,pairs=None):
        first,second,thresholds=(self.first,self.second,self.thresholds) if pairs is None else pairs
        started=time.monotonic_ns()
        try:
            q=np.asarray(qpos,dtype=float)
            if q.shape!=(self.model.nq,) or not np.all(np.isfinite(q)) or abs(float(q[3:7]@q[3:7])-1)>1e-8:
                raise ValueError("invalid_full_collision_qpos")
            self.data.qpos[:]=q; mujoco.mj_kinematics(self.model,self.data)
            failed,margin,queries,breach=self.native.partition(self.model,self.data,first,second,thresholds,thresholds)
            elapsed=time.monotonic_ns()-started
            if (type(breach)is not bool or type(queries)is not int or not 0<=queries<=len(first) or
                    np.isnan(margin) or (not np.isfinite(margin) and not (margin==float("inf") and queries==0)) or
                    (not breach and margin<0) or
                    np.asarray(failed).ndim!=1 or np.asarray(failed).dtype.kind not in "iu" or (breach and len(failed)!=1) or (not breach and len(failed)!=0)):
                raise ValueError("invalid_collision_checker_result")
            if breach:
                at=int(failed[0])
                if not 0<=at<len(first) or not margin<0:raise ValueError("invalid_collision_failure_pair")
                pair=(int(first[at]),int(second[at]))
                return CollisionResult(False,"collision_threshold",label,pair,float(margin),elapsed,queries)
            return CollisionResult(True,"clear",label,margin_m=float(margin),elapsed_ns=elapsed,queries=queries)
        except Exception as error:
            return CollisionResult(False,"collision_checker_invalid:"+type(error).__name__,label,elapsed_ns=time.monotonic_ns()-started)

    def check_park_hand_floor(self,qpos):
        # Normal monitoring already checks every retained pair. During park,
        # restore only the intentional hand-floor pairs, without duplicating it.
        if not len(self.park_hand_floor_pairs[0]):return CollisionResult(True,"clear","measured")
        return self._snapshot(qpos,"measured",self.park_hand_floor_pairs)

    def check(self,qpos,reference=None):
        result=self._snapshot(qpos,"measured")
        if not result.accepted or reference is None:return result
        try:
            reference=np.asarray(reference,dtype=float)
            if reference.shape!=(20,) or not np.all(np.isfinite(reference)):raise ValueError("invalid_next_collision_reference")
            q=np.array(qpos,dtype=float,copy=True);q[self.qids]=reference
        except Exception as error:
            return CollisionResult(False,"collision_checker_invalid:"+type(error).__name__,"next_reference")
        return self._snapshot(q,"next_reference")
