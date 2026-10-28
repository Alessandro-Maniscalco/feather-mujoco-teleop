"""Explicit coupled proof split: arms versus a global neck box; neck versus static.

No independent live-state check stands in for either full future/brake proof.
The existing fourteen-axis native ABI is padded only at the two-axis geometry
call; trajectory, derivative and source authority dimensions stay two.
"""
from dataclasses import dataclass,replace
from types import SimpleNamespace
import copy,math,time
import mujoco
import numpy as np
from .model import SimulationProfile,finite_vector


@dataclass(frozen=True)
class NeckPolicy:
    profile: SimulationProfile
    raw: dict

    @classmethod
    def from_profile(cls,profile):
        raw=profile.raw.get('neck_following')
        if raw is None:return None
        if (type(raw)is not dict or raw.get('schema')!='measured-head-neck-envelope-v1'
                or raw.get('geometry_policy')!='independent_brakes_global_neck_box_v1'
                or raw.get('controller')!='neck_inertia_passive_velocity_feedforward_v1'
                or (raw.get('max_submitted_source_lag_ns'),raw.get('source_lag_policy'))not in(
                    (40_000_000,None),(60_000_000,'head_only_60ms_v1'))):
            raise ValueError('explicit_neck_profile_required')
        joints=raw.get('joints')
        if type(joints)is not list or [j.get('name')for j in joints]!=['NwC','NpC']:
            raise ValueError('exact_neck_joint_order_required')
        for j in joints:
            for k in ('lower_rad','upper_rad','source_lower_rad','source_upper_rad',
                      'velocity_rad_s','acceleration_rad_s2','jerk_rad_s3','effort_nm'):
                if type(j.get(k))not in(int,float)or not math.isfinite(j[k]):raise ValueError('finite_neck_limits_required')
            if not j['source_lower_rad']<=j['lower_rad']<j['upper_rad']<=j['source_upper_rad']:
                raise ValueError('neck_operating_box_outside_source')
            if j['upper_rad']-j['lower_rad']<=2*profile.raw['joint_reserve_rad']:
                raise ValueError('neck_reserve_infeasible')
            if min(j[k]for k in ('velocity_rad_s','acceleration_rad_s2','jerk_rad_s3','effort_nm'))<=0:
                raise ValueError('positive_neck_caps_required')
        p=copy.deepcopy(profile.raw);p['joints']=copy.deepcopy(joints)
        for k in ('reference_velocity_fraction','reference_acceleration_fraction','reference_jerk_fraction'):
            x=raw.get(k)
            if type(x)not in(int,float)or not math.isfinite(x)or not 0<x<=1:raise ValueError('neck_reference_fraction')
            p[k]=x
        result=cls(SimulationProfile(p),copy.deepcopy(raw))
        if 'head_pair_policy'in raw or 'head_to_neck_clearance_m'in raw:
            if (raw.get('head_pair_policy')!='head_neck_only_3mm_v1'or raw.get('head_to_neck_clearance_m')!=.003 or
                    raw.get('head_pair_approval_sha256')!='60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef'):
                raise ValueError('explicit_scoped_head_neck_clearance_required')
        if np.any(result.profile.reference_acceleration**2/(2*result.profile.reference_jerk)>=result.profile.values('velocity_rad_s')):
            raise ValueError('neck_cancellation_velocity_reserve')
        return result

    @property
    def centre(self):return (self.profile.values('lower_rad')+self.profile.values('upper_rad'))/2
    @property
    def radius(self):return (self.profile.values('upper_rad')-self.profile.values('lower_rad'))/2


class NeckGeometry:
    def __init__(self,validator,policy):
        self.full_model=validator.model;self.policy=policy;self.native=validator.native;self.validator_owner=validator;self.last_arm_partition={}
        m=self.full_model.mj
        self.jids=np.array([m.joint(n).id for n in policy.profile.names]);self.qids=m.jnt_qposadr[self.jids].copy();self.dofs=m.jnt_dofadr[self.jids].copy()
        self.operating_bounds=tuple(zip(self.qids.tolist(),policy.profile.values('lower_rad').tolist(),policy.profile.values('upper_rad').tolist()))
        declared=np.array([[j['source_lower_rad'],j['source_upper_rad']]for j in policy.raw['joints']])
        if not np.array_equal(m.jnt_range[self.jids],declared):raise ValueError('neck_source_limits_changed')
        self.actuators=np.array([m.actuator(n+'_position').id for n in policy.profile.names])
        self.deadline_ns=None;self.last_partition={};self.max_spatial_cells=4095;self.static_envelope=None
        if not np.array_equal(m.actuator_forcerange[self.actuators,1],policy.profile.values('effort_nm')):
            raise ValueError('neck_source_effort_changed')
        jp=validator.joint_levers;common=(jp[validator.a]>0)&(jp[validator.b]>0)
        pair=np.where(common,0.,jp[validator.a]+jp[validator.b]);head=pair[:,self.jids]
        arm_affected=np.any(validator.pair_levers>0,axis=1);head_affected=np.any(head>0,axis=1)
        self.head_mask=head_affected&~arm_affected;self.arm_mask=~self.head_mask
        if not self.head_mask.any()or not(head_affected&arm_affected).any():raise ValueError('missing_coupled_neck_geometry')
        if np.any(validator.pair_levers[self.head_mask]):raise ValueError('head_static_partition_has_arm_motion')
        self.a=validator.a[self.head_mask].copy();self.b=validator.b[self.head_mask].copy();self.clearances=validator.clearances[self.head_mask].copy()
        # Remove the old held-neck uncertainty, replacing it with either the
        # complete moving box or the explicit head reference/tracking radius.
        held_error=head.sum(axis=1)*self.full_model.profile.raw['scene_rotation_error_rad']
        static_error=validator.scene_error-held_error
        if np.any(static_error < -1e-12):raise ValueError('negative_partition_uncertainty')
        static_error=np.maximum(static_error,0.)
        self.coupled=head_affected[self.arm_mask];self.arm_head_levers=head[self.arm_mask].copy();self.arm_static_error=static_error[self.arm_mask].copy()
        self.scene_error=static_error[self.head_mask].copy();self.levers=np.zeros((len(self.a),14));self.levers[:,:2]=head[self.head_mask]
        self.scratch=mujoco.MjData(m);self.planes=(m.geom_type[self.a]==mujoco.mjtGeom.mjGEOM_PLANE)|(m.geom_type[self.b]==mujoco.mjtGeom.mjGEOM_PLANE)
        self.invariant_dofs=np.concatenate((validator.invariant_rotation_dofs,self.full_model.dof_ids))
        validator.a=validator.a[self.arm_mask].copy();validator.b=validator.b[self.arm_mask].copy()
        validator.clearances=validator.clearances[self.arm_mask].copy();validator.pair_levers=validator.pair_levers[self.arm_mask].copy()
        validator.scene_error=(static_error+head@policy.radius)[self.arm_mask].copy()
        validator.planes=validator.planes[self.arm_mask].copy();validator.backend+='/global-neck-box-v1'
        if self.full_model.profile.raw.get('arm_spatial_partition_policy')=='factorized_pair_cartesian_v1':
            validator.backend+='/factorized-pairs-v1'
        self.arm_spatial_levers=np.column_stack((validator.pair_levers,self.arm_head_levers))
        self.arm_spatial_base=validator.clearances+self.arm_static_error
        self.arm_spatial_qids=np.r_[self.full_model.qpos_ids,self.qids]

    def refine_arm_box(self,qpos,position,radius):
        v=self.validator_owner
        policy=self.full_model.profile.raw.get('arm_spatial_partition_policy')
        options={} if policy is None else dict(policy=policy)
        result=self.native.spatial_box(self.full_model.mj,v.scratch,qpos,self.arm_spatial_qids,v.a,v.b,
            self.arm_spatial_base,self.arm_spatial_levers,np.r_[position,self.policy.centre],np.r_[radius,self.policy.radius],self.deadline_ns,**options)
        self.last_arm_partition=result[3];return result[:3]

    def _refine_arm_box_python(self,qpos,position,radius):
        """Prove every cell in the entire arm box times the global neck box.

        Split spatial coordinates, including arm uncertainty, rather than time.
        Each remaining pair must pass in both children. No earlier stopped arm
        is lost from the independent Cartesian interruption enclosure.
        """
        v=self.validator_owner;m=self.full_model.mj;data=v.scratch
        levers=np.column_stack((v.pair_levers,self.arm_head_levers))
        base=v.clearances+self.arm_static_error
        pending=[(np.r_[position,self.policy.centre],np.r_[radius,self.policy.radius],np.arange(len(v.a)))];visited=queries=0;minimum=math.inf
        while pending:
            if visited>=8191 or self.deadline_ns is not None and time.monotonic_ns()>=self.deadline_ns:
                self.last_arm_partition=dict(cells=visited,exhausted=True);return False,-math.inf,queries
            c,r,indices=pending.pop();visited+=1
            data.qpos[:]=qpos;data.qpos[self.full_model.qpos_ids]=c[:14];data.qpos[self.qids]=c[14:];mujoco.mj_kinematics(m,data)
            required=base[indices]+levers[indices]@r
            failed,margin,count,point_failure=self.native.partition(m,data,v.a[indices],v.b[indices],base[indices],required);queries+=count
            if point_failure:
                i=indices[failed[0]];self.last_arm_partition=dict(cells=visited,exhausted=False,point_failure_pair=[int(v.a[i]),int(v.b[i])]);return False,margin,queries
            minimum=min(minimum,margin)
            if not len(failed):continue
            indices=indices[failed];weights=np.max(levers[indices],axis=0)*r;axis=int(np.argmax(weights))
            if r[axis]<=1e-7:
                self.last_arm_partition=dict(cells=visited,exhausted=False,minimum_cell=True);return False,-math.inf,queries
            child=r.copy();child[axis]/=2;offset=np.zeros(16);offset[axis]=child[axis]
            pending.extend(((c-offset,child.copy(),indices),(c+offset,child.copy(),indices)))
        self.last_arm_partition=dict(cells=visited,exhausted=False)
        return True,minimum,queries

    def contains(self,qpos):
        q=np.asarray(qpos)
        return all(math.isfinite(float(q[i]))and lo<=q[i]<=hi for i,lo,hi in self.operating_bounds)

    def _cell_clearance(self,qpos,position,radius):
        m=self.full_model.mj;self.scratch.qpos[:]=finite_vector(qpos,m.nq)
        self.scratch.qpos[self.qids]=finite_vector(position,2);r=np.zeros(14);r[:2]=finite_vector(radius,2)
        if np.any(r<0):raise ValueError('nonnegative_neck_radius_required')
        mujoco.mj_kinematics(m,self.scratch)
        if self.native is not None:return self.native.enclosure(m,self.scratch,self.a,self.b,self.clearances,self.scene_error,self.levers,r)
        required=self.clearances+self.scene_error+self.levers@r;centres=self.scratch.geom_xpos
        lower=np.linalg.norm(centres[self.a]-centres[self.b],axis=1)-m.geom_rbound[self.a]-m.geom_rbound[self.b]
        candidates=np.flatnonzero(self.planes|(lower<=required));minimum=math.inf
        for i in candidates:
            distance=mujoco.mj_geomDistance(m,self.scratch,int(self.a[i]),int(self.b[i]),float(required[i])+1e-8,None)
            margin=distance-required[i]
            if not math.isfinite(distance):return False,-math.inf,len(candidates)
            minimum=min(minimum,margin)
            if margin<0:return False,minimum,len(candidates)
        return True,minimum,len(candidates)

    def clearance(self,qpos,position,radius):
        # Spatial cells cover the ENTIRE Cartesian product of possible neck
        # positions, including independently interrupted axes. This does not
        # replace a coupled horizon with a union of time-local path samples.
        centre=finite_vector(position,2);extent=finite_vector(radius,2)
        if np.any(extent<0):raise ValueError('nonnegative_neck_radius_required')
        if self.static_envelope is not None:
            anchor,margin=self.static_envelope
            if (np.all(abs(centre-self.policy.centre)+extent<=self.policy.radius) and
                    self.static_scene_contains(qpos)):
                self.last_partition=dict(cells=0,leaves=0,exhausted=False,reused_global_static_envelope=True)
                return True,margin,0
            self.last_partition=dict(cells=0,leaves=0,exhausted=False,global_envelope_scope=False)
            return False,-math.inf,0
        base_required=self.clearances+self.scene_error
        pending=[(centre,extent,np.arange(len(self.a)))];visited=queries=leaves=0;minimum=math.inf
        m=self.full_model.mj;data=self.scratch
        while pending:
            if visited>=self.max_spatial_cells or self.deadline_ns is not None and time.monotonic_ns()>=self.deadline_ns:
                self.last_partition=dict(cells=visited,leaves=leaves,exhausted=True)
                return False,-math.inf,queries
            c,r,indices=pending.pop();visited+=1
            data.qpos[:]=qpos;data.qpos[self.qids]=c;mujoco.mj_kinematics(m,data)
            req=base_required[indices]+self.levers[indices,:2]@r;a,b=self.a[indices],self.b[indices]
            low=np.linalg.norm(data.geom_xpos[a]-data.geom_xpos[b],axis=1)-m.geom_rbound[a]-m.geom_rbound[b]
            possible=np.flatnonzero(self.planes[indices]|(low<=req));failed=[]
            for at in possible:
                i=indices[at];distance=mujoco.mj_geomDistance(m,data,int(a[at]),int(b[at]),float(req[at])+1e-8,None);queries+=1
                if not math.isfinite(distance):return False,-math.inf,queries
                if distance<base_required[i]:
                    self.last_partition=dict(cells=visited,leaves=leaves,exhausted=False,rejected_centre=c.tolist(),pair=[int(a[at]),int(b[at])],point_margin_m=float(distance-base_required[i]))
                    return False,float(distance-base_required[i]),queries
                if distance<req[at]:failed.append(int(i))
                else:minimum=min(minimum,float(distance-req[at]))
            if not failed:leaves+=1;continue
            failed=np.array(failed,dtype=int)
            weights=np.max(self.levers[failed,:2],axis=0)*r;axis=int(np.argmax(weights))
            if r[axis]<=1e-5:
                self.last_partition=dict(cells=visited,leaves=leaves,exhausted=False)
                return False,-math.inf,queries
            child=r.copy();child[axis]/=2;offset=np.zeros(2);offset[axis]=child[axis]
            pending.extend(((c-offset,child.copy(),failed),(c+offset,child.copy(),failed)))
        self.last_partition=dict(cells=visited,leaves=leaves,exhausted=False)
        return True,minimum,queries

    def static_scene_contains(self,qpos):
        if self.static_envelope is None:return False
        if getattr(self.validator_owner,'scene_native',None)is not None:
            return self.validator_owner.scene_native_valid(self.static_envelope[0],qpos)
        q=finite_vector(qpos,self.full_model.mj.nq);delta=np.zeros(self.full_model.mj.nv)
        mujoco.mj_differentiatePos(self.full_model.mj,delta,1.,self.static_envelope[0],q)
        delta[self.dofs]=0;delta[self.invariant_dofs]=0;p=self.full_model.profile.raw
        return bool(self.full_model.root_scene_drift_valid(self.static_envelope[0],q,delta) and
                    np.all(abs(delta[6:])<=self.full_model.held_drift_bounds[6:]))

    def prepare_static_envelope(self,qpos,deadline_ns):
        if self.static_envelope is not None:raise RuntimeError('static_neck_envelope_already_prepared')
        old_limit,old_deadline=self.max_spatial_cells,self.deadline_ns
        self.max_spatial_cells=262143;self.deadline_ns=deadline_ns
        try:clear,margin,queries=self.clearance(qpos,self.policy.centre,self.policy.radius)
        finally:self.max_spatial_cells,self.deadline_ns=old_limit,old_deadline
        receipt=dict(accepted=clear,margin_m=margin if math.isfinite(margin)else None,queries=queries,partition=self.last_partition.copy(),model=self.full_model.identity,
                     centre=self.policy.centre.tolist(),radius=self.policy.radius.tolist(),proof='entire_cartesian_operating_box_plus_declared_static_scene_uncertainty')
        if clear:
            anchor=np.array(qpos,copy=True);anchor.flags.writeable=False;self.static_envelope=(anchor,margin)
        return receipt

    def validator(self):
        from .planner import CollisionValidator
        geometry=self
        class HeadValidator(CollisionValidator):
            def __init__(self):
                self.model=SimpleNamespace(mj=geometry.full_model.mj,profile=geometry.policy.profile,
                    identity=geometry.full_model.identity,qpos_ids=geometry.qids,dof_ids=geometry.dofs,
                    held_drift_bounds=geometry.full_model.held_drift_bounds,
                    root_scene_drift_valid=geometry.full_model.root_scene_drift_valid)
                self.backend='neck-static-reference-brake-v1';self.invariant_rotation_dofs=geometry.invariant_dofs;self.neck_geometry=None
            def _clearance(self,qpos,position,radius):return geometry.clearance(qpos,position,radius)
            def _validate(self,*args,**kwargs):
                geometry.deadline_ns=kwargs.get('deadline_ns',args[3] if len(args)>3 else None)
                try:
                    certificate=super()._validate(*args,**kwargs)
                    # Cache uncertainty remains anchored to the PROVEN scene.
                    # Reanchoring at each request would accumulate its drift.
                    if certificate.accepted and geometry.static_envelope is not None:
                        certificate=replace(certificate,origin_qpos=geometry.static_envelope[0].copy())
                    return certificate
                finally:geometry.deadline_ns=None
        return HeadValidator()
