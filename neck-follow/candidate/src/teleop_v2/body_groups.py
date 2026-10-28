"""Independent source/reference groups with one complete body collision proof.

Workers may propose one group's motion while preserving every other group's
existing finite pursuit, expiry brake and hold. Only a matching sole-owner
admission may replace a reference; this module grants no authority.
"""
from dataclasses import dataclass
from functools import cached_property
import hashlib,time,struct,math
import numpy as np
from .body_limits import BodyMotionProfile
from .body_geometry import BodyGeometry
from .motion import JointState,MotionGenerator,BrakeTrajectory,PolynomialTrajectory,ReferenceExecutor
from types import SimpleNamespace,MappingProxyType
from .runtime import future_path,pursuit_remaining_s
from .planner import PathCertificate
from .body_polynomial_codec import decode,HEADER

GROUPS=('left','right','head','torso','steering')
INDICES={'left':slice(0,7),'right':slice(7,14),'head':slice(14,16),'torso':slice(16,17),'steering':slice(17,20)}


@dataclass(frozen=True)
class BodyReferenceContext:
    mode: str
    state: JointState
    elapsed_s: float
    deadline_ns: int
    path_bytes: bytes | None
    brake_initial: JointState | None
    pursuit_budget_ns: int | None = None


def _context_executor(context,delay_s,submitted_ns,profile):
    if (type(delay_s)not in(int,float) or not np.isfinite(delay_s) or delay_s<0 or
            type(submitted_ns) is not int or not 0<=submitted_ns<=(1<<63)-1 or
            type(context) is not BodyReferenceContext or context.mode not in ('hold','pursuit','braking') or
            type(context.state) is not JointState or
            any(type(a) is not np.ndarray or a.shape!=(len(profile.names),)or not np.isfinite(a).all()for a in
                (context.state.position,context.state.velocity,context.state.acceleration)) or
            type(context.elapsed_s)not in(float,int) or not np.isfinite(context.elapsed_s) or context.elapsed_s<0 or
            type(context.deadline_ns) is not int or context.deadline_ns<0):
        raise ValueError('typed_finite_body_reference_context_required')
    budget=context.pursuit_budget_ns
    if context.mode=='pursuit':
        if (context.brake_initial is not None or type(budget) is not int or
                not 0<=budget<=round(profile.raw['max_candidate_s']*1e9)):
            raise ValueError('original_body_reference_progress_budget_required')
        path=decode(context.path_bytes)
    elif context.mode=='hold':
        if (context.path_bytes is not None or context.brake_initial is not None or budget is not None or
                np.any(context.state.velocity!=0)or np.any(context.state.acceleration!=0)):
            raise ValueError('canonical_body_hold_context_required')
        path=None
    else:
        if context.path_bytes is not None or type(context.brake_initial) is not JointState or budget is not None:
            raise ValueError('canonical_body_brake_context_required')
        path=BrakeTrajectory(context.brake_initial,profile)
    if path is not None:
        if len(path.sample(0).position)!=len(profile.names)or context.elapsed_s>path.duration+1e-12:
            raise ValueError('body_context_path_dimension_or_elapsed')
        actual=path.sample(context.elapsed_s)
        if any(not np.allclose(getattr(actual,k),getattr(context.state,k),rtol=0,atol=1e-9)
                for k in ('position','velocity','acceleration')):
            raise ValueError('body_context_reference_state_drift')
    executor=SimpleNamespace(path=path,state=context.state,elapsed=context.elapsed_s,deadline_ns=context.deadline_ns,
        mode=context.mode,profile=profile,pursuit_budget_ns=budget)
    return executor


def forecast(context,delay_s,submitted_ns,profile):
    return future_path(_context_executor(context,delay_s,submitted_ns,profile),delay_s,submitted_ns)


def reference_context(reference,path_bytes):
    """Canonical descriptor of the actual finite reference, never a lease."""
    r=reference;state=JointState.create(r.state.position,r.state.velocity,r.state.acceleration)
    if r.mode=='hold':return BodyReferenceContext('hold',JointState.create(state.position),0.,0,None,None)
    return BodyReferenceContext(r.mode,state,r.elapsed,r.deadline_ns,
        path_bytes if r.mode=='pursuit'else None,r.path.initial if r.mode=='braking'else None,
        r.pursuit_budget_ns if r.mode=='pursuit'else None)


def _predict_executor(context,delay_s,submitted_ns,profile):
    """Worker-only exact2ms transitions, including original expiry/braking.

    A continuous time-slice can differ from the executor at the last authority
    quantum. Match every bounded executor transition and its WHOLE remaining
    context. Defer pure samples until a transition or final state consumes them.
    No authority, actuation or solver is involved.
    """
    # Validate and decode once. Constructing a separate continuous forecast
    # here added no evidence and its return was discarded; exact prediction
    # still advances the same executor through every2ms quantum.
    executor=_context_executor(context,delay_s,submitted_ns,profile)
    dt=profile.raw['physics_period_s'];steps=round(delay_s/dt)
    if abs(steps*dt-delay_s)>1e-10:raise ValueError('whole_activation_physics_quanta_required')
    r=ReferenceExecutor(context.state.position,profile)
    r.state=JointState.create(context.state.position,context.state.velocity,context.state.acceleration)
    r.mode=context.mode;r.elapsed=context.elapsed_s;r.deadline_ns=context.deadline_ns
    r.pursuit_budget_ns=context.pursuit_budget_ns
    r.path=executor.path
    # The owner's per-step bound still applies to every supported profile.
    if steps and r.mode!='hold'and (
            not math.isfinite(dt)or dt<0 or dt>profile.raw['executor_period_s']+1e-10):
        raise ValueError('Invalid executor step')
    # Only defer arithmetic whose finite coefficients cannot overflow during
    # sampling. Extreme descriptors retain the original per-quantum law; this
    # fast-path bound is not a motion limit or a new acceptance criterion.
    if r.mode=='pursuit':
        coefficients=np.frombuffer(context.path_bytes,dtype='>f8',
            offset=HEADER.size+len(profile.names))
        deferred_safe=bool(np.all(abs(coefficients)<=1e50))
    elif r.mode=='braking':
        values=[r.path.duration,*r.path.initial.position,*r.path.initial.velocity,
            *r.path.initial.acceleration,*(v for axis in r.path.phases for phase in axis for v in phase)]
        deferred_safe=all(abs(v)<=1e50 for v in values)
    else:deferred_safe=True
    if not deferred_safe:
        for step in range(steps):
            if r.mode=='hold':break
            r.advance(dt,submitted_ns+round((step+1)*dt*1e9))
        return r
    # Intermediate samples are discarded unless a transition consumes them.
    # Preserve each2ms elapsed/budget update, including its floating arithmetic.
    pending_sample=False
    for step in range(steps):
        if r.mode=='hold':break
        boundary=submitted_ns+round((step+1)*dt*1e9)
        if r.authority_boundary(dt,boundary):
            if pending_sample:
                r.state=r.path.sample(r.elapsed)
                pending_sample=False
            r.brake()
        if r.path is not None:
            if r.mode=='pursuit'and r.pursuit_budget_ns is not None:
                r.pursuit_budget_ns-=round(dt*1e9)
            r.elapsed=min(r.elapsed+dt,r.path.duration)
            pending_sample=True
            if r.elapsed>=r.path.duration:
                r.state=r.path.sample(r.elapsed)
                pending_sample=False
                r.path=None;r.mode='hold';r.pursuit_budget_ns=None
    if pending_sample:r.state=r.path.sample(r.elapsed)
    return r

def predict_context(context,delay_s,submitted_ns,profile):
    r=_predict_executor(context,delay_s,submitted_ns,profile)
    return reference_context(r,context.path_bytes)


def _forecast_origin(executor,at_ns):
    """Exact first forecast sample without exporting a discarded stop.

    Match future_path's slice arithmetic, including its second zero slice;
    reading executor.state or a direct sample could round differently. A zero
    ordinary prefix keeps the full strict path because its brake owns time0.
    """
    if executor.path is None:return JointState.create(executor.state.position)
    path=executor.path.export()if hasattr(executor.path,'export')else executor.path
    remaining=path.slice(executor.elapsed)
    if executor.mode=='pursuit':
        allowed=pursuit_remaining_s(executor,at_ns)
        if allowed<remaining.duration:
            if allowed==0.:return future_path(executor,0.,at_ns).sample(0.)
            remaining=remaining.slice(0.,allowed)
            # Retain the original expiry-state brake/envelope validation; its
            # polynomial export/concatenation has no consumer for a new target.
            BrakeTrajectory(remaining.sample(remaining.duration),executor.profile)
            # Rare long descriptors retain the old combined phase-count guard.
            if any(len(axis)>27 for axis in remaining.axes):
                return future_path(executor,0.,at_ns).sample(0.)
    if remaining.duration==0.:return JointState.create(remaining.sample(remaining.duration).position)
    return remaining.slice(0.).sample(0.)


def context_key(contexts,submitted_ns,delay_s,*,names=GROUPS):
    """Bind a proposal to all original finite reference dependencies."""
    h=hashlib.sha256(struct.pack('!qd',submitted_ns,delay_s))
    for name in names:
        c=contexts[name];h.update(name.encode()+b'\0'+c.mode.encode()+b'\0')
        h.update(struct.pack('!dqq',c.elapsed_s,c.deadline_ns,-1 if c.pursuit_budget_ns is None else c.pursuit_budget_ns))
        for state in (c.state,c.brake_initial):
            h.update(b'0'if state is None else b'1')
            if state is not None:
                for key in ('position','velocity','acceleration'):
                    h.update(np.asarray(getattr(state,key),dtype='<f8').tobytes())
        raw=b''if c.path_bytes is None else c.path_bytes
        h.update(struct.pack('!I',len(raw)));h.update(raw)
    return h.hexdigest()


@dataclass(frozen=True)
class GroupProfile:
    parent: BodyMotionProfile
    group: str
    velocity_scale: float = 1.

    def __post_init__(self):
        if (type(self.parent) is not BodyMotionProfile or self.group not in GROUPS or
                type(self.velocity_scale) not in (float,int) or
                self.velocity_scale not in ((1.,.75)if self.group=='head'else(1.,))):
            raise ValueError('named_body_group_profile_required')

    @cached_property
    def axes(self):return self.parent.axes[INDICES[self.group]]
    @cached_property
    def names(self):return tuple(a.name for a in self.axes)
    def array(self,name):
        value=np.array([getattr(a,name)for a in self.axes]);value.flags.writeable=False
        return value
    @cached_property
    def lower(self):return self.array('lower')
    @cached_property
    def upper(self):return self.array('upper')
    @cached_property
    def reference_velocity(self):
        a=self.array('reference_velocity')*self.velocity_scale;a.flags.writeable=False;return a
    @cached_property
    def reference_acceleration(self):
        # The existing slow head alternative must also differ for short,
        # acceleration-limited moves. Synthesis uses4 instead of8rad/s²;
        # the complete-path/brake validator retains the original full caps.
        a=self.array('reference_acceleration')*(.5 if self.group=='head'and self.velocity_scale==.75 else 1.)
        a.flags.writeable=False;return a
    @cached_property
    def reference_jerk(self):return self.array('reference_jerk')
    @cached_property
    def motion_velocity(self):return self.array('velocity')
    @cached_property
    def max_brake_time(self):return self.array('max_brake_time_s')
    @cached_property
    def max_brake_travel(self):return self.array('max_brake_travel')
    @cached_property
    def raw(self):
        return MappingProxyType(dict(self.parent.raw,max_brake_s=max(self.max_brake_time),
                    reference_horizon_policy='source_and_simulation_budget_v2'))
    @cached_property
    def identity(self):
        return hashlib.sha256((self.parent.identity+':'+self.group+':'+str(self.velocity_scale)+':source_and_simulation_budget_v2'+
            (':head_synthesis_acceleration_half_v1'if self.group=='head'and self.velocity_scale==.75 else '')).encode()).hexdigest()


def finite_interval(polynomial,horizon):
    """A finite ordinary path, retaining a proved terminal hold if necessary."""
    ordinary=polynomial.slice(0.,min(horizon,polynomial.duration))
    return ordinary.pad_to(horizon)


@dataclass(frozen=True)
class GroupPlan:
    group: str
    ordinary: PolynomialTrajectory
    complete_body: PolynomialTrajectory
    certificate: PathCertificate
    body_profile_identity: str
    velocity_scale: float
    context_key: str
    attempts: tuple = ()
    activation_key: str | None = None

    @property
    def scheduled(self):
        """Own ordinary+terminal brake/rest, not a nonzero-velocity endpoint.

        The owner also limits pursuit to ordinary.duration and the ORIGINAL
        source deadline/progress budget. The rest of this path is no lease.
        """
        return PolynomialTrajectory(self.complete_body.duration,self.complete_body.axes[INDICES[self.group]])


class BodyGroupPlanner:
    def __init__(self,geometry,profile):
        if type(geometry) is not BodyGeometry or type(profile) is not BodyMotionProfile:
            raise ValueError('matching_twenty_axis_group_proof_required')
        self.geometry,self.profile=geometry,profile
        self.profiles={name:GroupProfile(profile,name)for name in GROUPS}
        self.generators={name:((1.,MotionGenerator(p)),)for name,p in self.profiles.items()}
        self.generators['head']+=((.75,MotionGenerator(GroupProfile(profile,'head',.75))),)
        self.validator=geometry.validator(profile)
        self.last_attempts=[]

    def propose(self,group,contexts,target,origin_qpos,ordinary_s,*,submitted_ns,delay_s,deadline_ns):
        if (group not in GROUPS or type(contexts) is not dict or set(contexts)!=set(GROUPS) or
                any(type(c) is not BodyReferenceContext for c in contexts.values()) or
                type(submitted_ns) is not int or submitted_ns<0 or
                type(deadline_ns) is not int or deadline_ns<0 or
                type(delay_s) not in (int,float) or not np.isfinite(delay_s) or not 0<=delay_s<=4*self.profile.executor_period_s or
                type(ordinary_s) not in (int,float) or not np.isfinite(ordinary_s) or
                not 0<ordinary_s<=self.profile.max_candidate_s):
            raise ValueError('exact_finite_body_group_contexts_and_deadline_required')
        origin=self.geometry._origin(origin_qpos)
        self.last_attempts=[]
        if time.monotonic_ns()>=deadline_ns:return None
        forecasts={name:forecast(contexts[name],delay_s,submitted_ns,self.profiles[name])for name in GROUPS}
        state=forecasts[group].sample(0.)
        paths=[]
        for scale,generator in self.generators[group]:
            path=generator.propose(state,target)
            if path is not None:paths.append((scale,path.export()))
        horizon=ordinary_s;minimum=min(horizon,self.profile.executor_period_s)
        while paths:
            for index,(scale,path) in enumerate(paths):
                if time.monotonic_ns()>=deadline_ns:return None
                began=time.monotonic_ns()
                final=horizon<=minimum and index==len(paths)-1
                # A known expensive rejected envelope must not consume the
                # whole job before its safer alternative can be considered.
                # Every attempt still needs a COMPLETE proof; partial/late
                # work is discarded under the unchanged global deadline.
                attempt_deadline=deadline_ns if final else min(deadline_ns,began+12_000_000)
                try:
                    own=finite_interval(path,horizon)
                    stop=BrakeTrajectory(own.sample(own.duration),self.profiles[group]).export()
                    complete=PolynomialTrajectory.combine(*(own.then(stop)if name==group else forecasts[name]for name in GROUPS))
                    proof=self.validator.validate_scheduled(complete,origin,deadline_ns=attempt_deadline)
                except ValueError:return None
                except TimeoutError:proof=None
                finished=time.monotonic_ns()
                reason='validation_deadline'if proof is None or finished>=attempt_deadline else proof.reason
                self.last_attempts.append(dict(ordinary_s=horizon,velocity_scale=scale,
                    started_ns=began,finished_ns=finished,deadline_ns=attempt_deadline,reason=reason))
                if finished>=deadline_ns:return None
                if proof is not None and proof.accepted and reason!='validation_deadline':
                    return GroupPlan(group,own,complete,proof,self.profile.identity,scale,
                        context_key(contexts,submitted_ns,delay_s),tuple(self.last_attempts))
                if reason not in ('joint_or_brake_envelope','collision_enclosure','validation_deadline'):return None
            if horizon<=minimum:return None
            horizon=max(minimum,horizon/2)
        return None
