"""Original-time gravity head intent for the complete-body reference owner.

This reuses only the tested quaternion mapping from the held-body coordinator.
It cannot start its old independent neck worker or write an actuator.
"""
from dataclasses import dataclass,replace
import math
import numpy as np
from .domain import SourceTime,INPUT_LIFETIME_NS,GenerationStamp
from .head_follow import gaze,initial_heading
from .body_limits import BodyMotionProfile
from .model import finite_vector


# Stay inside the strict range after signed-brake outward rounding (1e-12).
# This only narrows requested saturation; proof and physical bounds stay exact.
HEAD_TARGET_NUMERICAL_RESERVE_RAD = 1e-9


@dataclass(frozen=True)
class HeadInput:
    source: SourceTime
    stamp: object
    frame: object
    target: tuple
    orientation: tuple


class BodyHead:
    def __init__(self,supervisor,limits,measured):
        if type(limits)is not BodyMotionProfile:
            raise ValueError('complete_body_head_profile_required')
        self.supervisor,self.limits,self.measured=supervisor,limits,measured
        self.latest=None;self.anchor=None;self.anchor_context=None
        self.last_original=-1;self.fence=None

    def stamp(self):return replace(self.supervisor.stamp('left'),grab_generation=0)

    def _matches_stamp(self,stamp):
        # available() is queried at each final physics fence. Compare the same
        # seven fields as stamp() without allocating/validating two dataclasses.
        s=self.supervisor
        return (type(stamp)is GenerationStamp and stamp.grab_generation==0 and
            stamp.session_epoch==s.session_epoch and stamp.stop_generation==s.stop_generation and
            stamp.config_hash==s.config_hash and stamp.model_hash==s.model_hash and
            stamp.scene_revision==s.scene_revision and stamp.calibration_revision==s.calibration_revision)

    def withdraw(self):
        # Stop retains the physical heading. New session/Enable/calibration
        # changes anchor_context; X is display-only and changes neither.
        self.latest=None

    def accept(self,action,source,frame,now_ns):
        s=self.supervisor;stamp=self.stamp()
        if (action.stamp!=stamp or type(source)is not SourceTime or
                not source.valid(now_ns,s.source_clock_epoch)or source.upper_age(now_ns)>=s.latency_profile.input_ns or
                not s.connected or not s.operator_enabled or not s.calibrated or s.stop_latched or
                not s.healthy or not s.focused or not s.clock_valid or
                any(s._feedback_reason(side,now_ns)for side in s.channels)or s._video_reason(frame,now_ns)):
            return False
        context=(stamp.session_epoch,s.source_clock_epoch,stamp.config_hash,stamp.model_hash,
            stamp.scene_revision,stamp.calibration_revision)
        if context!=self.anchor_context:
            q=finite_vector(self.measured(),2,'measured head anchor')
            self.anchor=(initial_heading(action.head_orientation),float(q[0]))
            self.anchor_context=context;self.last_original=-1;self.latest=None
        if source.original<=self.last_original:return False
        yaw,pitch,horizontal=gaze(action.head_orientation)
        heading,q=self.anchor
        previous=self.latest.target[0]if self.latest is not None else q
        target=np.array((q+math.atan2(math.sin(yaw-heading),math.cos(yaw-heading))
            if horizontal>=.05 else previous,-pitch))
        low=self.limits.lower[14:16]+self.limits.tracking_error[14:16]+HEAD_TARGET_NUMERICAL_RESERVE_RAD
        high=self.limits.upper[14:16]-self.limits.tracking_error[14:16]-HEAD_TARGET_NUMERICAL_RESERVE_RAD
        target=np.maximum(low,np.minimum(high,target))
        self.last_original=source.original;self.fence=stamp
        self.latest=HeadInput(source,stamp,frame,tuple(float(v)for v in target),tuple(action.head_orientation))
        s.admit_presented_witness(frame,s.owner,s.session_epoch,now_ns)
        return True

    def available(self,sample,now_ns):
        s=self.supervisor
        return bool(type(sample)is HeadInput and self._matches_stamp(sample.stamp)and
            s.connected and s.operator_enabled and s.calibrated and not s.stop_latched and
            s.healthy and s.focused and s.clock_valid and
            sample.source.valid(now_ns,s.source_clock_epoch)and sample.source.upper_age(now_ns)<s.latency_profile.input_ns and
            not any(s._feedback_reason(side,now_ns)for side in s.channels)and not s._execution_video_reason(sample.frame,now_ns))
