"""One complete20-axis reference assembled from independent finite groups.

No network, actuator, solver or collision query runs here. A configured runtime
must additionally admit source/session/grab/Stop/operation authority and actual
measured drift. This retains the original absolute deadline supplied by that
owner; a different channel's commit never renews it.
"""
from dataclasses import dataclass,fields
import hashlib,math,uuid
import numpy as np
from .body_groups import GROUPS,INDICES,GroupProfile,GroupPlan,BodyReferenceContext,context_key,reference_context
from .body_limits import BodyMotionProfile
from .body_polynomial_codec import encode,decode,canonicalize,HEADER,MAGIC,PHASE
from .motion import JointState,ReferenceExecutor
from .motion import PolynomialTrajectory
from .planner import PathCertificate


@dataclass(frozen=True)
class ReferenceSnapshot:
    owner_epoch: str
    contexts: tuple
    revisions: tuple
    submitted_ns: int
    delay_s: float
    key: str
    activation_step: int


@dataclass(frozen=True)
class PreparedBodyReferences:
    owner_epoch: str
    revisions: tuple
    step: int
    now_ns: int
    members: tuple


class BodyReferences:
    def __init__(self,initial,profile,model_identity,*,proof_model_identity=None):
        if (type(profile) is not BodyMotionProfile or type(initial) is not JointState or
                any(type(a) is not np.ndarray or a.shape!=(20,)or not np.isfinite(a).all()for a in
                    (initial.position,initial.velocity,initial.acceleration)) or
                np.any(initial.velocity!=0)or np.any(initial.acceleration!=0)or
                type(model_identity) is not str or not model_identity or
                proof_model_identity is not None and(type(proof_model_identity)is not str or not proof_model_identity)):
            raise ValueError('matching_stationary_twenty_axis_reference_origin_required')
        self.profile,self.model_identity=profile,model_identity
        self.epoch=uuid.uuid4().hex;self._now=-1;self._step_index=0;self.last_rejection=None
        self._refs={name:ReferenceExecutor(initial.position[INDICES[name]],GroupProfile(profile,name))for name in GROUPS}
        self._revisions={name:0 for name in GROUPS};self._bytes={name:None for name in GROUPS}
        self.proof_model_identity=model_identity if proof_model_identity is None else proof_model_identity
        self.certificate_identity=hashlib.sha256((self.proof_model_identity+':'+profile.identity).encode()).hexdigest()

    def _time(self,now_ns):
        if type(now_ns) is not int or not 0<=now_ns<=(1<<63)-1 or now_ns<self._now:
            raise ValueError('monotonic_body_reference_owner_time_required')
        self._now=now_ns

    @property
    def state(self):
        return JointState.create(*(np.concatenate([getattr(self._refs[name].state,key)for name in GROUPS])
            for key in ('position','velocity','acceleration')))

    def mode(self,group):return self._refs[group].mode
    def deadline(self,group):return self._refs[group].deadline_ns
    def stationary_at(self,group,target):
        """A no-motion reference needs no replacement or renewed permission.

        Zero current velocity alone is insufficient: a pursuit can accelerate
        next. Require every phase of its retained path to be constant at the
        same target. This conservative check may keep unnecessary work, but
        cannot discard a future movement or an in-progress brake.
        """
        ref=self._refs[group];goal=np.asarray(target)
        if (goal.shape!=ref.state.position.shape or not np.isfinite(goal).all()or
                not np.all(abs(ref.state.position-goal)<=1e-12)or
                np.any(ref.state.velocity!=0)or np.any(ref.state.acceleration!=0)):
            return False
        if ref.mode=='hold':return True
        if ref.mode!='pursuit'or type(ref.path)is not PolynomialTrajectory:return False
        return all(abs(phase.position-goal[i])<=1e-12 and
            phase.velocity==phase.acceleration==phase.jerk==0
            for i,axis in enumerate(ref.path.axes)for phase in axis)
    @property
    def at_rest(self):return all(r.mode=='hold'for r in self._refs.values())

    def snapshot(self,submitted_ns,delay_s):
        self._time(submitted_ns)
        if type(delay_s)not in(int,float)or not math.isfinite(delay_s)or not 0<=delay_s<=4*self.profile.executor_period_s:
            raise ValueError('finite_body_activation_lead_required')
        steps=round(delay_s/self.profile.physics_period_s)
        if abs(steps*self.profile.physics_period_s-delay_s)>1e-10:
            raise ValueError('whole_physics_quantum_activation_required')
        contexts={}
        for name,ref in self._refs.items():
            contexts[name]=reference_context(ref,self._bytes[name])
        return ReferenceSnapshot(self.epoch,tuple(contexts.items()),tuple(self._revisions.items()),
            submitted_ns,float(delay_s),context_key(contexts,submitted_ns,delay_s),self._step_index+steps)

    def _reject(self,reason):
        self.last_rejection=reason
        return False

    def commit(self,plan,snapshot,now_ns,deadline_ns):
        return self.commit_many((plan,),snapshot,now_ns,{plan.group:deadline_ns}if type(plan)is GroupPlan else {})

    def commit_many(self,plans,snapshot,now_ns,deadlines):
        """Validate the complete batch before replacing any group reference.

        Every member must carry the SAME exact complete-body certificate/path.
        Absolute source deadlines remain independent, including when a short
        head lease and a longer lift lease share one collision computation.
        """
        prepared=self.prepare_many(plans,snapshot,now_ns,deadlines)
        if prepared is None:return False
        self.adopt(prepared)
        return True

    def prepare_many(self,plans,snapshot,now_ns,deadlines):
        self._time(now_ns);self.last_rejection=None
        if (type(plans)is not tuple or not plans or any(type(p)is not GroupPlan for p in plans)or
                len({p.group for p in plans})!=len(plans)or type(deadlines)is not dict or
                set(deadlines)!={p.group for p in plans}):self._reject('exact_group_batch_required');return None
        prepared=[];first=plans[0]
        shared=self._prepare_shared(first,snapshot,now_ns)
        if shared is None:return None
        whole,whole_bytes=shared;certificate=first.certificate
        for plan in plans:
            # The normal owned message shares one graph through pickle's memo.
            # Distinct graphs still need exact canonical equivalence. No member
            # can replace the proof checked once for this whole transaction.
            if (plan.body_profile_identity!=first.body_profile_identity or plan.context_key!=first.context_key or
                    plan.activation_key!=first.activation_key or plan.group not in GROUPS):
                self._reject('group_context_or_activation');return None
            if plan.complete_body is not first.complete_body and encode(plan.complete_body)!=whole_bytes:
                self._reject('batch_complete_proof_mismatch');return None
            if type(plan.certificate)is not PathCertificate or plan.certificate is not certificate and any(
                    not np.array_equal(getattr(plan.certificate,f.name),getattr(certificate,f.name))
                    if isinstance(getattr(certificate,f.name),np.ndarray)else
                    getattr(plan.certificate,f.name)!=getattr(certificate,f.name)
                    for f in fields(certificate)):
                self._reject('batch_complete_proof_mismatch');return None
            result=self._prepare_member(plan,whole,whole_bytes,now_ns,deadlines[plan.group])
            if result is None:return None
            own_bytes,budget=result
            prepared.append((plan.group,own_bytes,budget,deadlines[plan.group]))
        return PreparedBodyReferences(self.epoch,tuple(self._revisions.items()),self._step_index,now_ns,tuple(prepared))

    def adopt(self,prepared):
        if (type(prepared)is not PreparedBodyReferences or prepared.owner_epoch!=self.epoch or
                prepared.revisions!=tuple(self._revisions.items())or prepared.step!=self._step_index or
                prepared.now_ns!=self._now):raise ValueError('unchanged_prepared_body_references_required')
        paths=tuple((name,decode(raw),raw,budget,deadline)for name,raw,budget,deadline in prepared.members)
        for group,own,raw,budget,deadline in paths:
            self._refs[group].commit(own,deadline,pursuit_budget_ns=budget)
            self._bytes[group]=raw;self._revisions[group]+=1

    def _prepare_shared(self,plan,snapshot,now_ns):
        if (type(plan) is not GroupPlan or type(snapshot) is not ReferenceSnapshot or
                snapshot.owner_epoch!=self.epoch or
                snapshot.activation_step!=self._step_index or
                plan.group not in GROUPS or plan.body_profile_identity!=self.profile.identity or
                plan.context_key!=snapshot.key or
                snapshot.submitted_ns>now_ns):self._reject('group_context_or_activation');return None
        if plan.activation_key is None:
            if snapshot.revisions!=tuple(self._revisions.items()):self._reject('group_context_or_activation');return None
        else:
            actual={n:reference_context(self._refs[n],self._bytes[n])for n in GROUPS}
            if (type(plan.activation_key)is not str or plan.activation_key!=context_key(actual,
                    snapshot.submitted_ns+round(snapshot.delay_s*1e9),0.)):
                self._reject('activation_reference_context');return None
        if context_key(dict(snapshot.contexts),snapshot.submitted_ns,snapshot.delay_s)!=snapshot.key:
            self._reject('snapshot_context_mutated');return None
        certificate=plan.certificate
        if (type(certificate)is not PathCertificate or certificate.accepted is not True or certificate.model_identity!=self.certificate_identity or
                certificate.proof_kind!='scheduled' or
                type(certificate.horizon_s)not in(int,float)or type(certificate.minimum_margin_m)not in(int,float)or
                not math.isfinite(certificate.horizon_s) or not math.isfinite(certificate.minimum_margin_m) or
                certificate.minimum_margin_m<0 or
                abs(certificate.horizon_s-plan.complete_body.duration)>1e-9):self._reject('group_certificate');return None
        # Canonical bounded reconstruction excludes instance method injection.
        raw,whole=canonicalize(plan.complete_body)
        if len(whole.axes)!=20:
            self._reject('group_polynomial_shape_or_horizon');return None
        current=self.state;origin=whole.sample(0.)
        if any(not np.allclose(getattr(current,k),getattr(origin,k),rtol=0,atol=1e-9)
                for k in ('position','velocity','acceleration')):self._reject('body_reference_origin');return None
        return whole,raw

    def _prepare_member(self,plan,whole,whole_bytes,now_ns,deadline_ns):
        if type(deadline_ns)is not int or not now_ns<deadline_ns<=(1<<63)-1:
            self._reject('group_context_or_activation');return None
        ordinary_bytes,ordinary=canonicalize(plan.ordinary)
        if (len(ordinary.axes)!=len(self._refs[plan.group].profile.names)or
                not 0<ordinary.duration<=min(self.profile.max_candidate_s,whole.duration)):
            self._reject('group_polynomial_shape_or_horizon');return None
        # Both byte strings came from canonicalize in this one preparation.
        # A contiguous subset retains exactly those validated phases/joins;
        # compare the ordinary coefficient prefix without rebuilding/rechecking
        # the same subset. Immutable bytes still cross prepare/adopt.
        selection=INDICES[plan.group];axes=whole.axes[selection]
        offset=HEADER.size+len(whole.axes)+PHASE.size*sum(len(axis)for axis in whole.axes[:selection.start])
        begin=offset;ordinary_offset=HEADER.size+len(ordinary.axes)
        for axis,prefix in zip(axes,ordinary.axes):
            size=PHASE.size*len(prefix)
            if len(prefix)>len(axis)or whole_bytes[offset:offset+size]!=ordinary_bytes[ordinary_offset:ordinary_offset+size]:
                self._reject('ordinary_prefix');return None
            offset+=PHASE.size*len(axis);ordinary_offset+=size
        own_bytes=(HEADER.pack(MAGIC,len(axes),whole.duration)+bytes(len(axis)for axis in axes)+whole_bytes[begin:offset])
        budget=min(math.floor(ordinary.duration*1e9+1e-6),deadline_ns-now_ns)
        budget-=budget%round(self.profile.physics_period_s*1e9)
        if budget<=0:self._reject('no_remaining_ordinary_budget');return None
        return own_bytes,budget

    def brake(self,group=None):
        names=GROUPS if group is None else(group,)
        if any(name not in GROUPS for name in names):raise ValueError('named_body_reference_group_required')
        for name in names:
            ref=self._refs[name]
            if ref.mode=='pursuit':
                ref.brake();self._bytes[name]=None;self._revisions[name]+=1

    def advance(self,now_ns,*,boundary_ns=None):
        self._time(now_ns)
        boundary=now_ns if boundary_ns is None else boundary_ns
        if type(boundary)is not int or not now_ns<=boundary<=now_ns+round(self.profile.executor_period_s*1e9):
            raise ValueError('bounded_prospective_body_authority_boundary_required')
        for name,ref in self._refs.items():
            old_mode=ref.mode
            ref.advance(self.profile.physics_period_s,boundary)
            if old_mode!=ref.mode:
                self._revisions[name]+=1
                if ref.mode!='pursuit':self._bytes[name]=None
        self._step_index+=1
        return self.state
