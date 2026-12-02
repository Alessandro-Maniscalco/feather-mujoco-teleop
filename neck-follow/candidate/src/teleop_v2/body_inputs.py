"""Explicit independently armed direct-stick or legacy click-modified body leases, without physics or SDK operations."""
from dataclasses import dataclass
import math
from .domain import SourceTime, INPUT_LIFETIME_NS, _ns


def _axis(value):
    if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>1:
        raise ValueError('normalized_finite_controller_axis_required')
    return float(value)


@dataclass(frozen=True)
class BodyControls:
    left_stick: tuple[float,float]
    right_stick: tuple[float,float]
    l3: bool
    r3: bool
    triggers: tuple[float | None, float | None] | None = None

    def __post_init__(self):
        for values in (self.left_stick,self.right_stick):
            if type(values) is not tuple or len(values)!=2:
                raise ValueError('exact_immutable_two_axis_sticks_required')
            for value in values: _axis(value)
        if type(self.l3) is not bool or type(self.r3) is not bool:
            raise ValueError('actual_l3_r3_button_states_required')
        if self.triggers is not None:
            if type(self.triggers) is not tuple or len(self.triggers) != 2:
                raise ValueError('exact_left_right_triggers_required')
            for trigger in self.triggers:
                if trigger is not None and _axis(trigger) < 0:
                    raise ValueError('normalized_trigger_required')


@dataclass(frozen=True)
class BodyInputPolicy:
    forward_m_s: float
    yaw_rad_s: float
    lift_m_s: float
    deadzone: float = .15
    binding: str = 'l3-r3-robot-relative-v1'

    def __post_init__(self):
        if (self.binding not in ('l3-r3-robot-relative-v1','direct-stick-r3-robot-relative-v1','direct-stick-robot-relative-v1') or
                any(type(v) not in (int,float) or not math.isfinite(v) or v<=0
                    for v in (self.forward_m_s,self.yaw_rad_s,self.lift_m_s)) or
                type(self.deadzone) not in (int,float) or not 0<self.deadzone<1):
            raise ValueError('explicit_approved_body_binding_and_finite_si_caps_required')

    def scale(self,value):
        value=_axis(value)
        return math.copysign(max(0.,abs(value)-self.deadzone)/(1-self.deadzone),value)


@dataclass(frozen=True)
class BodyVelocity:
    forward_m_s: float = 0.
    yaw_rad_s: float = 0.
    lift_m_s: float = 0.
    base_active: bool = False
    torso_active: bool = False
    source: SourceTime | None = None
    sequence: int | None = None


class BodyInputGate:
    """Sole-owner state. Each new authority needs current neutral per stick.

    One original XR acquisition contains both actual sticks. Other actions never
    renew this lease. Input expiry brakes; a fresh intact-session sample can
    renew intent without renewing an expired command. Neutral arming belongs
    to the unchanged authority; command expiry alone outputs zero.
    Authority/tracking/Stop/Enable loss fences each channel independently.
    The output is intent only; it cannot admit an unproved actuator trajectory.
    """
    def __init__(self,policy,clock_epoch,*,latency_profile_name='local-v1'):
        if type(policy) is not BodyInputPolicy or type(clock_epoch) is not str or not clock_epoch:
            raise ValueError('typed_body_policy_and_original_clock_required')
        from .latency_profile import latency_profile
        self.latency_profile=latency_profile(latency_profile_name)
        self.policy,self.clock_epoch=policy,clock_epoch
        self._direct=(policy.binding!='l3-r3-robot-relative-v1',
                      policy.binding=='direct-stick-robot-relative-v1')
        self.context=None;self.continuity=None;self.last_sequence=-1;self.last_original=-1
        self.source=None;self.controls=None;self.last_now=-1
        self._release=[False,False];self._pressed=[None,None];self._active=[False,False]

    def _time(self,now_ns):
        _ns(now_ns)
        if now_ns<self.last_now:raise ValueError('body_owner_clock_regressed')
        self.last_now=now_ns

    def withdraw(self,channel=None):
        indices=(0,1) if channel is None else (('base','torso').index(channel),)
        for i in indices:self._release[i]=False;self._pressed[i]=None;self._active[i]=False

    def _authority(self,context,base_ready,torso_ready,continuity):
        if (type(context) is not tuple or not context or
                any(type(v) not in (str,int) or type(v) is str and not v for v in context) or
                type(base_ready) is not bool or type(torso_ready) is not bool):
            raise ValueError('trusted_exact_body_authority_context_required')
        if (type(continuity) is not tuple or len(continuity)!=2 or
                any(type(c) is not tuple or len(c)!=2 or
                    any(type(v) is not int or v<0 for v in c) for c in continuity)):
            raise ValueError('trusted_focus_tracking_continuity_required')
        if context!=self.context:
            self.context=context;self.source=None;self.controls=None
            self.last_sequence=-1;self.last_original=-1;self.withdraw()
        if self.continuity is not None:
            for i,(old,new) in enumerate(zip(self.continuity,continuity)):
                if old!=new:self.withdraw(('base','torso')[i])
        self.continuity=continuity
        for i,ready in enumerate((base_ready,torso_ready)):
            if not ready:self.withdraw(('base','torso')[i])

    def update(self,controls,source,sequence,now_ns,*,context,base_ready,torso_ready,continuity=((0,0),(0,0))):
        self._time(now_ns);self._authority(context,base_ready,torso_ready,continuity)
        _ns(sequence)
        if type(controls) is not BodyControls or type(source) is not SourceTime:
            raise ValueError('typed_original_body_controls_required')
        if (sequence<=self.last_sequence or source.original<=self.last_original or
                not source.valid(now_ns,self.clock_epoch) or source.upper_age(now_ns)>=self.latency_profile.input_ns):
            return False
        self.last_sequence,self.last_original=sequence,source.original
        self.source,self.controls=source,controls
        neutral=(all(abs(v)<=self.policy.deadzone for v in controls.left_stick),
                 abs(controls.right_stick[1])<=self.policy.deadzone)
        for i,(pressed,ready) in enumerate(zip((controls.l3,controls.r3),(base_ready,torso_ready))):
            if not ready:continue
            if self._direct[i]:
                self._release[i]=self._release[i] or bool(neutral[i])
                self._active[i]=self._release[i] and not neutral[i]
                continue
            if not pressed:
                self._active[i]=False
                # Neutral release arms one later click; natural thumb motion
                # can deflect the stick before the button closes. Authority
                # withdrawal or the click itself consumes this evidence.
                self._release[i]=self._release[i] or bool(neutral[i])
            elif self._pressed[i] is False and self._release[i]:
                self._active[i]=True;self._release[i]=False
            self._pressed[i]=pressed
        return True

    def sample(self,now_ns,*,context,base_ready,torso_ready,continuity=((0,0),(0,0))):
        self._time(now_ns);self._authority(context,base_ready,torso_ready,continuity)
        if (self.source is None or not self.source.valid(now_ns,self.clock_epoch) or
                self.source.upper_age(now_ns)>=self.latency_profile.input_ns):
            return BodyVelocity()
        base=self._active[0] and base_ready;torso=self._active[1] and torso_ready
        c,p=self.controls,self.policy
        # XR forward/up are negative vertical; stick-right requests clockwise.
        return BodyVelocity(-p.scale(c.left_stick[1])*p.forward_m_s if base else 0.,
            -p.scale(c.left_stick[0])*p.yaw_rad_s if base else 0.,
            -p.scale(c.right_stick[1])*p.lift_m_s if torso else 0.,
            base,torso,self.source,self.last_sequence)
