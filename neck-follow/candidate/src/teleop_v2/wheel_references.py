"""Finite three-wheel reference, without root/source/actuator authority.

The containing sole owner admits its original L3 lease and whole-body/root
conditions. Prepare precedes any batch mutation; adopt consumes that unchanged
private preparation. No other channel can extend the original wheel deadline.
"""
from dataclasses import dataclass
import math,uuid
import numpy as np
from .body_dynamics import WheelLimits
from .body_drive import WheelPlan
from .body_groups import BodyReferenceContext,forecast,reference_context,context_key
from .body_polynomial_codec import encode,decode,exact_phase_prefix
from .motion import JointState,ReferenceExecutor,brake_bounds
from .wheel_motion import WheelExecutor,predict_context as wheel_prediction,proportional_path,bounds


@dataclass(frozen=True)
class WheelSnapshot:
    epoch: str
    revision: int
    activation_step: int
    submitted_ns: int
    delay_s: float
    context: BodyReferenceContext


@dataclass(frozen=True)
class PreparedWheels:
    epoch: str
    revision: int
    step: int
    now_ns: int
    deadline_ns: int
    budget_ns: int
    path_bytes: bytes


class WheelReferences:
    def __init__(self,initial,limits,*,max_activation_s=.12):
        if type(max_activation_s)not in(int,float)or max_activation_s not in(.12,.16):
            raise ValueError('declared_wheel_activation_bound_required')
        self.max_activation_s=max_activation_s
        self.owner_boundary_ns=round(max_activation_s/4*1e9)
        if (type(initial)is not JointState or type(limits)is not WheelLimits or
                any(type(v)is not np.ndarray or v.shape!=(3,)or not np.isfinite(v).all()
                    for v in (initial.position,initial.velocity,initial.acceleration))or
                np.any(initial.velocity!=0)or np.any(initial.acceleration!=0)):
            raise ValueError('stationary_three_wheel_origin_required')
        self.limits=limits;self.reference=WheelExecutor(initial.position,limits)
        self.epoch=uuid.uuid4().hex;self.revision=0;self.step=0;self.now=-1;self.path_bytes=None

    def _time(self,now_ns):
        if type(now_ns)is not int or not 0<=now_ns<=(1<<63)-1 or now_ns<self.now:
            raise ValueError('monotonic_wheel_owner_time_required')
        self.now=now_ns

    @property
    def state(self):return self.reference.state
    @property
    def at_rest(self):return self.reference.mode=='hold'

    def snapshot(self,now_ns,delay_s):
        self._time(now_ns)
        if (type(delay_s)not in(int,float)or not math.isfinite(delay_s)or not 0<=delay_s<=self.max_activation_s or
                abs(round(delay_s/.002)*.002-delay_s)>1e-10):
            raise ValueError('whole_wheel_activation_physics_quanta_required')
        context=reference_context(self.reference,self.path_bytes)
        return WheelSnapshot(self.epoch,self.revision,self.step+round(delay_s/.002),now_ns,float(delay_s),context)

    def prepare(self,plan,snapshot,now_ns,deadline_ns):
        self._time(now_ns)
        if (type(plan)is not WheelPlan or type(snapshot)is not WheelSnapshot or snapshot.epoch!=self.epoch or
                snapshot.activation_step!=self.step or snapshot.submitted_ns>now_ns or
                plan.limits_identity!=self.limits.identity or type(deadline_ns)is not int or
                not now_ns<deadline_ns<=(1<<63)-1):return None
        if plan.activation_key is None:
            if snapshot.revision!=self.revision:return None
            expected=(wheel_prediction(snapshot.context,snapshot.delay_s,snapshot.submitted_ns,self.limits).state
                if self.limits.brake_policy=='proportional_twist_v1'else
                forecast(snapshot.context,snapshot.delay_s,snapshot.submitted_ns,self.limits).sample(0.))
        else:
            current=reference_context(self.reference,self.path_bytes)
            if (type(plan.activation_key)is not str or plan.activation_key!=context_key({'wheels':current},
                    snapshot.submitted_ns+round(snapshot.delay_s*1e9),0.,names=('wheels',))):return None
            expected=current.state
        whole=decode(encode(plan.scheduled));ordinary=decode(encode(plan.ordinary))
        if len(whole.axes)!=3 or len(ordinary.axes)!=3 or not exact_phase_prefix(whole,ordinary):return None
        if self.limits.brake_policy=='proportional_twist_v1'and not proportional_path(whole):return None
        if not 0<ordinary.duration<=.2:return None
        if any(not np.allclose(getattr(self.state,k),getattr(s,k),rtol=0,atol=1e-9)
            for s in (expected,whole.sample(0.))for k in ('position','velocity','acceleration')):return None
        # Recheck the numerical certificate fields against the actual bounded
        # coefficients; the worker's summary is not authority.
        _,_,v,a,j=whole.extrema();p=self.limits
        stop,travel,peak=(bounds(v,a,p)if p.brake_policy=='proportional_twist_v1'else
            brake_bounds(v,a,p.reference_acceleration,p.reference_jerk))
        if (np.any(v>p.velocity_rad_s+1e-9)or np.any(a>p.reference_acceleration_rad_s2+1e-9)or
                np.any(j>p.reference_jerk_rad_s3+1e-9)or np.any(peak>p.velocity_rad_s+1e-9)or
                np.any(stop>p.max_brake_time_s)or np.any(travel>p.max_brake_travel_rad)):
            return None
        end=whole.sample(whole.duration)
        if max(np.max(abs(end.velocity)),np.max(abs(end.acceleration)))>1e-9:return None
        budget=min(math.floor(ordinary.duration*1e9+1e-6),deadline_ns-now_ns)
        budget-=budget%2_000_000
        if budget<=0:return None
        return PreparedWheels(self.epoch,self.revision,self.step,now_ns,deadline_ns,budget,encode(whole))

    def adopt(self,prepared):
        if (type(prepared)is not PreparedWheels or prepared.epoch!=self.epoch or
                prepared.revision!=self.revision or prepared.step!=self.step or prepared.now_ns!=self.now):
            raise ValueError('unchanged_prepared_wheel_reference_required')
        path=decode(prepared.path_bytes)
        self.reference.commit(path,prepared.deadline_ns,pursuit_budget_ns=prepared.budget_ns)
        self.path_bytes=prepared.path_bytes;self.revision+=1

    def brake(self):
        if self.reference.mode=='pursuit':
            self.reference.brake();self.path_bytes=None;self.revision+=1

    def advance(self,now_ns,*,boundary_ns=None):
        self._time(now_ns);old=self.reference.mode
        boundary=now_ns if boundary_ns is None else boundary_ns
        if type(boundary)is not int or not now_ns<=boundary<=now_ns+self.owner_boundary_ns:
            raise ValueError('bounded_prospective_wheel_authority_boundary_required')
        self.reference.advance(.002,boundary);self.step+=1
        if self.reference.mode!=old:
            self.revision+=1
            if self.reference.mode!='pursuit':self.path_bytes=None
        return self.state
