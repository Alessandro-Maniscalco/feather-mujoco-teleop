"""Twenty-coordinate whole-body geometric boxes, without motion authority.

One worker-private scratch state; original pair exclusions/clearances remain.
All independently interrupted joint positions must fit the supplied Cartesian
box. Velocity/effort/trajectory/source admission belongs to the calling owner.
The declared floor-only root invariance does not admit arbitrary world obstacles.
"""
import hashlib
import json
import math
import mujoco
import numpy as np
from .model import finite_vector
from .planner import CollisionValidator
from .body_limits import BODY_NAMES


class BodyGeometry:
    def __init__(self, model, *, root_translation_error_m=None, root_rotation_error_rad=None,root_pose_error_policy='independent_pair_v1',native_box_policy='checked_per_call_v1'):
        if type(root_pose_error_policy)is not str or root_pose_error_policy not in('independent_pair_v1','fixed_world_floor_v1'):
            raise ValueError('explicit_body_root_pose_error_policy_required')
        self.root_pose_error_policy=root_pose_error_policy
        if type(native_box_policy)is not str or native_box_policy not in('checked_per_call_v1','owned_immutable_constants_v1'):
            raise ValueError('explicit_body_native_box_policy_required')
        self.native_box_policy=native_box_policy
        self.owned_native=None
        self.model = model
        m = model.mj
        if not model.flat_floor_invariance:
            raise ValueError('declared_body_root_envelope_required')
        model.prove_flat_floor_invariance()
        self.names = BODY_NAMES
        if len(self.names) != 20 or len(set(self.names)) != 20:
            raise ValueError('exact_twenty_named_body_coordinates_required')
        self.jids = np.array([m.joint(n).id for n in self.names])
        expected = [mujoco.mjtJoint.mjJNT_HINGE]*20
        expected[16] = mujoco.mjtJoint.mjJNT_SLIDE
        if list(m.jnt_type[self.jids]) != expected:
            raise ValueError('declared_body_joint_units_changed')
        self.units = tuple('metres' if i == 16 else 'radians' for i in range(20))
        self.qids = m.jnt_qposadr[self.jids].copy()
        self.dofs = m.jnt_dofadr[self.jids].copy()
        self.scratch = mujoco.MjData(m)
        original = CollisionValidator(model)
        neck = original.neck_geometry
        if original.native is None or neck is None:
            raise ValueError('qualified_body_geometry_backend_required')
        self.native = original.native
        if self.native.body_spatial_function is None:
            raise ValueError('twenty_axis_native_proof_unavailable')
        self.invariant_dofs = original.invariant_rotation_dofs.copy()
        scalar = {j for j in range(m.njnt) if int(m.jnt_type[j]) in
                  (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))}
        if scalar - set(self.jids) != set(original.invariant_rotation_joints):
            raise ValueError('uncovered_body_joint_or_unproved_wheel_invariance')
        self.first = np.r_[original.a, neck.a]
        self.second = np.r_[original.b, neck.b]
        self.clearances = np.r_[original.clearances, neck.clearances]
        if len(set(zip(self.first, self.second))) != len(self.first):
            raise ValueError('duplicate_whole_body_pair_obligation')
        joint = original.joint_levers
        common = (joint[self.first] > 0) & (joint[self.second] > 0)
        pair = np.where(common, 0., joint[self.first] + joint[self.second])
        self.levers = pair[:, self.jids].copy()
        held = model.joint_geometry_error.copy()
        held[self.jids] = 0
        p = model.profile.raw
        self.root_translation = self._uncertainty(root_translation_error_m, p['scene_translation_error_m'])
        self.root_rotation = self._uncertainty(root_rotation_error_rad, p['scene_rotation_error_rad'])
        different = original.root_body[self.first] != original.root_body[self.second]
        self.scene_error = (different * (2*self.root_translation +
            (original.radius[self.first]+original.radius[self.second])*self.root_rotation) + pair @ held)
        if root_pose_error_policy=='fixed_world_floor_v1':
            floor=m.geom('floor').id
            static_first=(self.first==floor)&(m.geom_bodyid[self.first]==0)&(original.root_body[self.second]>0)
            static_second=(self.second==floor)&(m.geom_bodyid[self.second]==0)&(original.root_body[self.first]>0)
            free=np.flatnonzero(m.jnt_type==mujoco.mjtJoint.mjJNT_FREE)
            if (len(free)!=1 or np.any(m.jnt_pos[free[0]]!=0)or
                    int(m.geom_type[floor])!=int(mujoco.mjtGeom.mjGEOM_PLANE)or
                    np.any(different & ~(static_first|static_second))):
                raise ValueError('exact_one_free_root_and_fixed_world_floor_required')
            # Only the robot's root moves. For each floor pair, translation
            # contributes delta_z and tilt contributes R*delta_angle. R is
            # the existing conservative moving-geometry root radius; the
            # exactly fixed plane contributes no uncertain root transform.
            moving_radius=np.where(static_first,original.radius[self.second],original.radius[self.first])
            self.scene_error=different*(self.root_translation+moving_radius*self.root_rotation)+pair@held
        self.required = self.clearances + self.scene_error
        self.pair_identity = hashlib.sha256(np.c_[self.first,self.second].tobytes()).hexdigest()
        # Default proof identity already binds these errors in model.profile.
        # Explicit larger uncertainty needs its OWN proof context; otherwise
        # a narrower certificate could be accepted by a wider drift guard.
        self.proof_identity=model.identity
        if (self.root_translation!=p['scene_translation_error_m']or self.root_rotation!=p['scene_rotation_error_rad']):
            self.proof_identity=hashlib.sha256(json.dumps(dict(schema='body-root-uncertainty-proof-v1',
                model=model.identity,pairs=self.pair_identity,root_translation_error_m=self.root_translation,
                root_rotation_error_rad=self.root_rotation,required_sha256=hashlib.sha256(self.required.tobytes()).hexdigest()),
                sort_keys=True).encode()).hexdigest()
        if root_pose_error_policy!='independent_pair_v1':
            self.proof_identity=hashlib.sha256(json.dumps(dict(schema='body-root-pose-policy-v1',
                model=self.proof_identity,policy=root_pose_error_policy,
                required_sha256=hashlib.sha256(self.required.tobytes()).hexdigest()),sort_keys=True).encode()).hexdigest()
        for a in (self.jids,self.qids,self.dofs,self.invariant_dofs,self.first,
                  self.second,self.clearances,self.levers,self.scene_error,self.required):
            a.flags.writeable = False
        if native_box_policy=='owned_immutable_constants_v1':
            from .distance_batch import OwnedBodySpatialBox
            self.owned_native=OwnedBodySpatialBox(self.native,model.mj,self.qids,self.first,self.second,
                self.required,self.levers,model_identity=model.identity,geometry_identity=self.proof_identity)

    @staticmethod
    def _uncertainty(value, minimum):
        result = minimum if value is None else value
        if type(result) not in (int,float) or not math.isfinite(result) or result < minimum:
            raise ValueError('body_uncertainty_cannot_silently_narrow')
        return float(result)

    def _origin(self, qpos):
        q = finite_vector(qpos,self.model.mj.nq,'original measured body configuration')
        if abs(float(q[3:7] @ q[3:7])-1) > 1e-8:
            raise ValueError('unit_measured_root_quaternion_required')
        return q

    def box(self, origin, centre, radius, *, deadline_ns=None):
        q = self._origin(origin)
        centre = finite_vector(centre,20,'body box centre')
        radius = finite_vector(radius,20,'body box radius')
        if np.any(radius < 0):
            raise ValueError('nonnegative_dimensioned_body_radius_required')
        result=(self.owned_native.box(self.model.mj,self.scratch,q,centre,radius,
            model_identity=self.model.identity,geometry_identity=self.proof_identity,deadline_ns=deadline_ns)
            if self.owned_native is not None else self.native.body_spatial_box(self.model.mj,self.scratch,q,self.qids,
                self.first,self.second,self.required,self.levers,centre,radius,deadline_ns))
        return dict(accepted=result[0],margin_m=result[1],queries=result[2],partition=result[3],
            model=self.model.identity,geometry=self.proof_identity,pairs=self.pair_identity,
            scope='Entire joint Cartesian box plus declared root/held uncertainty; geometry only')

    def validator(self, profile):
        """Reuse full ordinary/independent-brake algebra with SI axis arrays."""
        from .body_limits import BodyMotionProfile
        from types import SimpleNamespace
        if type(profile) is not BodyMotionProfile or profile.names != self.names:
            raise ValueError('matching_dimensioned_body_profile_required')
        source = self.model.mj.jnt_range[self.jids]
        if any(a.source_lower != lo or a.source_upper != hi
               for a,(lo,hi) in zip(profile.axes,source)):
            raise ValueError('body_motion_source_ranges_changed')
        geometry = self
        identity = hashlib.sha256((self.proof_identity+':'+profile.identity).encode()).hexdigest()
        class BodyValidator(CollisionValidator):
            # Twenty-coordinate down-camera/park forecasts can need finer
            # signed state boxes. Every attempt unions the ENTIRE horizon,
            # retains the256-interval cap and the same worker deadline.
            brake_refinement_intervals=(.05,.02,.01,.005)
            # The signed union is tighter for coordinated arm/head/steering
            # motion. Prove it before spending the finite worker slice on the
            # loose symmetric box for moving paths; no safety bound changes.
            brake_preflight_intervals=(.05,)
            def __init__(self):
                self.model = SimpleNamespace(mj=geometry.model.mj,profile=profile,identity=identity,
                    qpos_ids=geometry.qids,dof_ids=geometry.dofs)
                self.neck_geometry = None
                self.backend = 'twenty-axis-dimensioned-independent-brakes-v1'
                self.deadline_ns = None
            def _clearance(self,qpos,position,radius):
                result = geometry.box(qpos,position,radius,deadline_ns=self.deadline_ns)
                return result['accepted'],result['margin_m'],result['queries']
            def _validate(self,*args,**kwargs):
                self.deadline_ns = kwargs.get('deadline_ns',args[3] if len(args)>3 else None)
                try:
                    return super()._validate(*args,**kwargs)
                finally:
                    self.deadline_ns = None
            def drift_valid(self,certificate,qpos,reference):
                if not certificate.accepted or certificate.model_identity != identity:
                    return False
                try:
                    origin = geometry._origin(certificate.origin_qpos)
                    current = geometry._origin(qpos)
                    target = finite_vector(reference,20,'body admission reference')
                except ValueError:
                    return False
                actual = current[geometry.qids]
                if (np.any(actual<profile.lower) or np.any(actual>profile.upper) or
                        np.any(abs(actual-target)>profile.tracking_error)):
                    return False
                # The sole free root's XY translation and world yaw are
                # invariant only under the already proved named flat floor.
                def normal(q):
                    w,x,y,z=map(float,q[3:7])
                    return np.array((2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))
                a,b=normal(origin),normal(current)
                # Fixed3D vectors: keep the same component products, norm and
                # angle, without np.cross's general axis/broadcast machinery.
                cross=np.array((a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]))
                tilt=math.atan2(float(np.linalg.norm(cross)),float(a@b))
                return bool(abs(current[2]-origin[2])<=geometry.root_translation and
                            tilt<=geometry.root_rotation)
        return BodyValidator()
