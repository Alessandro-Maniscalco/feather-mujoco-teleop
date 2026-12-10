"""Offline site contract. No SDK import, hardware initializer or motor I/O.

Measured observation age and calibrated joint mapping are independent of API
call time. SDK target plans remain non-executable until physical qualification.
"""
from dataclasses import dataclass,replace
from types import MappingProxyType
import math
from typing import Mapping,Optional


def number(value):
    if isinstance(value,bool) or not math.isfinite(float(value)):
        raise ValueError('Nonfinite or boolean numeric value')
    return float(value)


@dataclass(frozen=True)
class JointMap:
    name: str
    motor: str
    side: str
    sign: int
    zero: float
    lower: float
    upper: float
    velocity: float
    acceleration: float
    jerk: float
    effort: float

    def __post_init__(self):
        if not isinstance(self.name,str) or not isinstance(self.motor,str) or not self.name or not self.motor or self.side not in ('left','right') or type(self.sign) is not int or self.sign not in (-1,1):
            raise ValueError('Invalid joint identity or sign')
        values=[number(x) for x in (self.zero,self.lower,self.upper,self.velocity,self.acceleration,self.jerk,self.effort)]
        if values[1]>=values[2] or min(values[3:])<=0:raise ValueError('Invalid joint limits')
        for key,value in zip(('zero','lower','upper','velocity','acceleration','jerk','effort'),values):object.__setattr__(self,key,value)

    def from_motor(self,value):return self.sign*(number(value)-self.zero)
    def to_motor(self,value):return self.zero+self.sign*number(value)


@dataclass(frozen=True)
class SiteProfile:
    sdk_version: str
    model_sha256: str
    joints: tuple[JointMap,...]
    maximum_observation_age_s: float
    maximum_clock_uncertainty_s: float
    gravity_owner: str='sdk'
    maximum_field_skew_s: Optional[float]=None
    maximum_joint_skew_s: Optional[float]=None

    def __post_init__(self):
        if self.sdk_version!='0.2.0':raise ValueError('This plan describes documented SDK 0.2.0 only')
        if not isinstance(self.model_sha256,str) or len(self.model_sha256)!=64 or any(x not in '0123456789abcdef' for x in self.model_sha256):raise ValueError('Invalid model fingerprint')
        if type(self.joints) is not tuple or len(self.joints)!=14 or len({j.name for j in self.joints})!=14 or len({j.motor for j in self.joints})!=14:
            raise ValueError('Require fourteen distinct arm joints/motors')
        if any(sum(j.side==s for j in self.joints)!=7 for s in ('left','right')):raise ValueError('Require seven joints per side')
        if not 0<number(self.maximum_observation_age_s)<=.25:raise ValueError('Observation age exceeds existing feedback bound')
        if not 0<=number(self.maximum_clock_uncertainty_s)<self.maximum_observation_age_s:raise ValueError('Invalid clock proof limit')
        object.__setattr__(self,'maximum_observation_age_s',number(self.maximum_observation_age_s))
        object.__setattr__(self,'maximum_clock_uncertainty_s',number(self.maximum_clock_uncertainty_s))
        for key in ('maximum_field_skew_s','maximum_joint_skew_s'):
            value=getattr(self,key)
            if value is None or not 0<=number(value)<=self.maximum_observation_age_s:
                raise ValueError('Require explicit bounded '+key)
            object.__setattr__(self,key,number(value))
        if self.gravity_owner!='sdk':raise ValueError('Exactly one SDK gravity owner is required for this plan')


@dataclass(frozen=True)
class JointSample:
    position: float
    velocity: float
    effort: float
    observed_s: float
    sequence: int
    latest_observed_s: Optional[float]=None
    field_times: Optional[Mapping[str,float]]=None


def measured_sample(position,velocity,effort,field_times,sequence):
    """Use the oldest real field observation, never the API call's time."""
    if set(field_times)!={'position','velocity','effort'}:raise ValueError('Missing per-field observation timestamp')
    times={key:number(value) for key,value in field_times.items()}
    return JointSample(number(position),number(velocity),number(effort),min(times.values()),sequence,
                       max(times.values()),MappingProxyType(times))


@dataclass(frozen=True)
class FeedbackFrame:
    sequence: int
    clock_domain: str
    uncertainty_s: float
    enabled: bool
    gravity_enabled: bool
    physical_stop: bool
    faults: tuple[str,...]
    samples: Mapping[str,JointSample]
    control_modes: Optional[Mapping[str,str]]=None
    coherence_source: Optional[str]=None


class FeedbackGate:
    """Retain measured values, reject reordered/forged freshness, never enable."""
    def __init__(self,profile):
        self.profile=profile;self.last_sequence=-1;self.samples={};self.frame=None;self.rejected=False

    def observe(self,frame,now):
        now=number(now)
        if not isinstance(frame.sequence,int) or isinstance(frame.sequence,bool) or frame.sequence<=self.last_sequence:
            raise ValueError('Reordered feedback frame')
        self.rejected=True  # retain observations for diagnostics, inhibit new plans on bad newer data
        if frame.clock_domain!='robot-monotonic':raise ValueError('Unmapped motor clock')
        uncertainty=number(frame.uncertainty_s)
        if not 0<=uncertainty<=self.profile.maximum_clock_uncertainty_s:raise ValueError('Motor clock uncertainty')
        if not all(type(x) is bool for x in (frame.enabled,frame.gravity_enabled,frame.physical_stop)):
            raise ValueError('Missing robot mode observation')
        if not isinstance(frame.faults,tuple) or any(not isinstance(x,str) or not x for x in frame.faults):
            raise ValueError('Invalid motor fault observation')
        if (not isinstance(frame.control_modes,Mapping) or set(frame.control_modes)!={'left','right'}
                or any(x not in ('targets','impedance') for x in frame.control_modes.values())):
            raise ValueError('Missing or unknown SDK arm control mode')
        if frame.coherence_source not in ('atomic_snapshot','shared_lock_snapshot','coherent_replay'):
            raise ValueError('Missing coherent value/timestamp acquisition')
        expected={j.motor for j in self.profile.joints}
        if set(frame.samples)!=expected:raise ValueError('Missing or unexpected motor observation')
        result={};admitted_samples={}
        for joint in self.profile.joints:
            sample=frame.samples[joint.motor]
            q=joint.from_motor(sample.position);v=joint.sign*number(sample.velocity);effort=joint.sign*number(sample.effort)
            stamp=number(sample.observed_s)
            if not isinstance(sample.sequence,int) or isinstance(sample.sequence,bool) or sample.sequence<0:raise ValueError('Invalid motor sequence')
            latest=stamp if sample.latest_observed_s is None else number(sample.latest_observed_s)
            if latest<stamp:raise ValueError('Invalid field timestamp interval')
            if latest>now+uncertainty or now-stamp+uncertainty>self.profile.maximum_observation_age_s:
                raise ValueError('Stale or future motor observation')
            if latest-stamp>self.profile.maximum_field_skew_s:
                raise ValueError('Position/velocity/effort observation skew')
            previous=self.samples.get(joint.motor)
            if sample.field_times is not None:
                if not isinstance(sample.field_times,Mapping) or set(sample.field_times)!={'position','velocity','effort'}:
                    raise ValueError('Missing per-field source timestamps')
                times={key:number(value) for key,value in sample.field_times.items()}
                if min(times.values())!=stamp or max(times.values())!=latest:
                    raise ValueError('Field timestamps disagree with observation interval')
                if previous and previous.field_times is not None:
                    for field,field_stamp in times.items():
                        old_stamp=previous.field_times[field]
                        if field_stamp<old_stamp:
                            raise ValueError('Reordered '+field+' observation')
                        if field_stamp==old_stamp and getattr(sample,field)!=getattr(previous,field):
                            raise ValueError('Cached '+field+' changed without source time')
                sample=replace(sample,field_times=MappingProxyType(times))
            elif previous and previous.field_times is not None:
                raise ValueError('Per-field source timestamps cannot be dropped')
            if previous and (sample.sequence<previous.sequence or stamp<previous.observed_s):raise ValueError('Reordered motor observation')
            if previous and sample.sequence==previous.sequence and sample!=previous:raise ValueError('Cached observation changed without new measurement')
            if previous and stamp==previous.observed_s and latest==(previous.observed_s if previous.latest_observed_s is None else previous.latest_observed_s) and (
                    sample.position,sample.velocity,sample.effort)!=(previous.position,previous.velocity,previous.effort):
                raise ValueError('New sequence cannot change cached values without source time')
            if not joint.lower<=q<=joint.upper:raise ValueError('Measured joint outside profile limits')
            if abs(v)>joint.velocity:raise ValueError('Measured velocity outside profile limits')
            if abs(effort)>joint.effort:raise ValueError('Measured effort outside profile limits')
            result[joint.name]=dict(position_rad=q,velocity_rad_s=v,effort_nm=effort,
                                    observed_s=stamp,age_upper_s=max(0.,now-stamp+uncertainty),source_sequence=sample.sequence)
            admitted_samples[joint.motor]=sample
        # No partial update can make old measurements fresh after a rejected frame.
        oldest=min(s.observed_s for s in frame.samples.values())
        newest=max(s.observed_s if s.latest_observed_s is None else s.latest_observed_s for s in frame.samples.values())
        if newest-oldest>self.profile.maximum_joint_skew_s:
            raise ValueError('Joint observation frame is not time coherent')
        self.samples=MappingProxyType(admitted_samples)
        self.frame=replace(frame,samples=self.samples,control_modes=MappingProxyType(dict(frame.control_modes)))
        self.last_sequence=frame.sequence;self.rejected=False
        return result

    def fresh(self,now):
        if self.frame is None:return False
        return all(0<=number(now)-s.observed_s+self.frame.uncertainty_s<=self.profile.maximum_observation_age_s for s in self.samples.values())

    def motion_ready(self,now):
        f=self.frame
        return bool(f and not self.rejected and self.fresh(now) and f.enabled and f.gravity_enabled
                    and not f.physical_stop and not f.faults and all(x=='targets' for x in f.control_modes.values()))

    def sdk_target_plan(self,positions,now):
        """Pure parameter translation, not a validated SDK trajectory or command.

        Actual hardware needs a trajectory/Stop qualification matching the SDK's
        local planner. No boolean or profile can authorize execution here.
        """
        if not self.motion_ready(now):raise ValueError('Measured robot state does not permit motion')
        if set(positions)!={j.name for j in self.profile.joints}:raise ValueError('Incomplete canonical joint target')
        plans={s:dict(positions={},max_velocities={},max_accelerations={},max_jerks={},
                      target_velocities={},target_accelerations={},additional_torques={}) for s in ('left','right')}
        for joint in self.profile.joints:
            q=number(positions[joint.name])
            if not joint.lower<=q<=joint.upper:raise ValueError('Target outside site joint limits')
            p=plans[joint.side];p['positions'][joint.motor]=joint.to_motor(q)
            p['max_velocities'][joint.motor]=joint.velocity;p['max_accelerations'][joint.motor]=joint.acceleration;p['max_jerks'][joint.motor]=joint.jerk
            p['target_velocities'][joint.motor]=0.;p['target_accelerations'][joint.motor]=0.;p['additional_torques'][joint.motor]=0.
        return dict(scope='offline SDK parameter plan',execution_authorized=False,sdk_version=self.profile.sdk_version,
                    model_sha256=self.profile.model_sha256,gravity_owner='sdk',feedback_sequence=self.last_sequence,arms=plans)
