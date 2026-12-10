"""In-process Cartesian control for an injected, sole SDK 0.2.0 owner.

No SDK imports, discovery, lifecycle calls, network listener or second planner.
Shadow mode is the default. Execution requires the actual owner's qualification
callback and the joint bridge's real exact-path/expiry/stop hooks. This module
does not manufacture those hooks or physical acceptance evidence.
"""
from __future__ import annotations

from dataclasses import dataclass
import inspect
import copy
import math
import threading
import time
from types import MappingProxyType
from typing import Mapping
import uuid

from .site_contract import number
from .runtime_diagnostics import emit


QUALIFICATIONS=("owner_qualified","path_qualified","stop_qualified",
                "measured_feedback","wrist_goals","calibration","camera_registration")


@dataclass(frozen=True)
class ModelJointObservation:
    position: float
    observed_s: float

    def __post_init__(self):
        object.__setattr__(self,"position",number(self.position))
        object.__setattr__(self,"observed_s",number(self.observed_s))


def pose_values(position,quaternion):
    if len(position)!=3 or len(quaternion)!=4:
        raise ValueError("Position metres and XYZW quaternion required")
    p=[number(v) for v in position];q=[number(v) for v in quaternion]
    norm=math.sqrt(sum(v*v for v in q))
    if abs(norm-1.)>.001:
        raise ValueError("Wrist quaternion must be unit XYZW")
    return dict(position_m=p,quaternion_xyzw=[v/norm for v in q])


def control_pose(value):
    return pose_values([value.x_m,value.y_m,value.z_m],[value.qx,value.qy,value.qz,value.qw])


class SDK020CartesianRuntime:
    """Connect coherent feedback, native IK and the injected joint bridge.

    non_arm_observer(frame) reads every non-arm model joint as a
    ModelJointObservation under the bridge's real writer-shared lock. Source
    times are robot monotonic seconds. An empty mapping is permitted only for a
    model with no non-arm joints. No missing state becomes a neutral pose.

    owner_capabilities() is the approved owner's live qualification export,
    not a JSON flag loaded here. Its all-true result alone is insufficient: each
    executing target still requires the bridge's exact path and expiry receipt.
    The default gateway has no physical owner factory and remains unavailable.
    """
    def __init__(self, bridge, kinematics, non_arm_observer, *,
                 execution_requested=False, owner_capabilities=None,
                 clock=time.monotonic, registration_factory=None):
        if type(execution_requested) is not bool or not callable(non_arm_observer):
            raise ValueError("Explicit execution mode and model observer required")
        if owner_capabilities is not None and not callable(owner_capabilities):
            raise TypeError("Owner qualification must be a callable")
        if bridge.reader.profile!=kinematics.profile:
            raise ValueError("IK and SDK must share the exact site profile")
        if bridge.state()["active"]:
            raise ValueError("Cannot attach runtime to another active command stream")
        self.bridge,self.kinematics=bridge,kinematics
        self.non_arm_observer=non_arm_observer
        self.execution_requested=execution_requested
        self.owner_capabilities=owner_capabilities
        self.clock=clock
        self.runtime_epoch=uuid.uuid4().hex
        self.registration_source=None
        self.registration_binding=None
        if registration_factory is not None:
            self.bind_registration(registration_factory(self.runtime_epoch))
        self._lock=threading.RLock()
        self._session=None;self._sequence=-1
        self._action_id=0;self._calibration_sequence=0
        self._calibrated=self._grip_mode=self._stop_latched=False
        self._alignment=None
        self._model=None;self._feedback=None;self._last_ik=None
        self._reason="Shadow runtime. No physical target submission."
        self._error=None;self._closed=False
        self._non_arm_previous={}
        self.diagnostics=None
        if execution_requested:
            capabilities=self._capabilities()
            missing=[key for key in QUALIFICATIONS if not capabilities[key]]
            if missing:
                raise RuntimeError("Physical owner binding unavailable: "+", ".join(missing)+
                                   ". No targets, enable or lifecycle calls were made.")

    def _capabilities(self):
        result=dict(version=1,**dict.fromkeys(QUALIFICATIONS,False))
        if self.owner_capabilities is not None:
            observed=self.owner_capabilities()
            if inspect.isawaitable(observed):
                if inspect.iscoroutine(observed):observed.close()
                raise TypeError("Owner capabilities must be synchronous")
            if not isinstance(observed,Mapping) or type(observed.get("version")) is not int or observed["version"]!=1:
                raise ValueError("Qualified owner capability version required")
            for key in QUALIFICATIONS:
                if type(observed.get(key)) is not bool:
                    raise ValueError("Missing observed owner capability: "+key)
                result[key]=observed[key]
        # Shadow mode never advertises permission, even with a recorded owner export.
        if not self.execution_requested:
            result["owner_qualified"]=False
        result["wrist_goal_control"]=self.execution_requested and all(result[k] for k in QUALIFICATIONS)
        result.update(head_control=False,base_control=False,torso_control=False,gripper_control=False)
        return result

    def bind_registration(self, source):
        """Bind an approved source epoch without initializing capture or granting motion."""
        from .physical_registration import fingerprint
        if self.registration_source is not None:
            raise ValueError("Registration restart requires a new runtime epoch")
        binding=getattr(source,"binding",None)
        if (not isinstance(binding,dict) or type(binding.get("version")) is not int or binding["version"]!=1
                or binding.get("runtime_epoch")!=self.runtime_epoch
                or binding.get("model_sha256")!=self.bridge.reader.profile.model_sha256
                or not isinstance(binding.get("registration_epoch"),str) or not binding["registration_epoch"]
                or not callable(getattr(source,"cached",None))
                or not callable(getattr(source,"latest",None))):
            raise ValueError("Exact runtime/model registration source required")
        fingerprint(binding["model_sha256"]);fingerprint(binding.get("mount_sha256"))
        self.registration_source=source
        self.registration_binding=copy.deepcopy(binding)

    def measured_registration_snapshot(self, position_uncertainty):
        """Complete source-timed model export with externally approved encoder bounds."""
        from .physical_registration import JointSnapshot
        from .camera_contract import TimeInterval
        with self._lock:
            model=self._observe()
            if not isinstance(position_uncertainty,Mapping) or set(position_uncertainty)!=set(model["positions"]):
                raise ValueError("Approved encoder uncertainties for every model joint required")
            return JointSnapshot(self.runtime_epoch,self.bridge.reader.profile.model_sha256,
                model["feedback_sequence"],TimeInterval(model["oldest_observed_s"]-model["uncertainty_s"],
                                                        model["latest_observed_s"]+model["uncertainty_s"]),
                dict(model["positions"]),dict(position_uncertainty),"measured_joint_feedback")

    def _verify_camera_observation(self,msg):
        """Source-camera freshness is robot-side, never a client scale assertion."""
        source=self.registration_source
        if source is None:
            raise ValueError("Actual per-frame camera registration source missing")
        now=number(self.clock())
        record=source.cached(msg.displayed_frame_id,now=now)
        if inspect.isawaitable(record):
            if inspect.iscoroutine(record):record.close()
            raise TypeError("Registered camera source must be synchronous")
        if not isinstance(record,dict):
            raise ValueError("Displayed camera registration missing or expired")
        if any(record.get(key)!=value for key,value in self.registration_binding.items()):
            raise ValueError("Retired camera/runtime/model/mount registration")
        frame=record.get("frame",{});interval=record.get("capture_pose_interval_s",())
        if (frame.get("frame_id")!=msg.displayed_frame_id or
                abs(number(frame.get("capture_time_s"))-number(msg.displayed_capture_time_s))>1e-6
                or len(interval)!=2 or not number(interval[0])<=number(frame["capture_time_s"])<=number(interval[1])
                or number(interval[1])>now or now-number(interval[0])>.5):
            raise ValueError("Displayed camera identity/timing failed robot-side freshness")

    def begin_session(self, epoch):
        with self._lock:
            if self._closed or not isinstance(epoch,str) or not epoch:
                raise ValueError("Valid authenticated participant epoch required")
            if self.execution_requested:
                # No enable/lifecycle action. Session changes stop old targets.
                self.bridge.bind_session(epoch)
                self.bridge.start_watchdog()
            self._session,self._sequence=epoch,-1
            self._action_id=0;self._calibration_sequence=0
            self._calibrated=self._grip_mode=self._stop_latched=False
            self._alignment=None
            self._last_ik=None
            self._reason="Awaiting fresh tracked arm goals."

    def _model_observation(self, frame):
        extras=self.non_arm_observer(frame)
        if inspect.isawaitable(extras):
            if inspect.iscoroutine(extras):extras.close()
            raise TypeError("Model observation must be synchronous")
        arm_names={j.name for j in self.bridge.reader.profile.joints}
        expected=set(self.kinematics.joints)-arm_names
        if not isinstance(extras,Mapping) or set(extras)!=expected:
            raise ValueError("Complete explicit non-arm model observations required")
        now=number(self.clock());profile=self.bridge.reader.profile
        positions={};times=[];latest=[];accepted={}
        for joint in profile.joints:
            sample=frame.samples[joint.motor]
            positions[joint.name]=joint.from_motor(sample.position)
            times.append(sample.observed_s)
            latest.append(sample.latest_observed_s if sample.latest_observed_s is not None else sample.observed_s)
        for name,sample in extras.items():
            if not isinstance(sample,ModelJointObservation):
                raise TypeError("Source-timed model observation required: "+name)
            if sample.observed_s>now+frame.uncertainty_s or now-sample.observed_s+frame.uncertainty_s>profile.maximum_observation_age_s:
                raise ValueError("Stale or future non-arm model observation")
            old=self._non_arm_previous.get(name)
            if old and (sample.observed_s<old.observed_s or
                        sample.observed_s==old.observed_s and sample.position!=old.position):
                raise ValueError("Reordered or changed cached non-arm observation")
            positions[name]=sample.position;times.append(sample.observed_s);latest.append(sample.observed_s)
            accepted[name]=sample
        if max(latest)-min(times)>profile.maximum_joint_skew_s:
            raise ValueError("Complete model observation is not time coherent")
        self.kinematics.configuration(positions)
        self._non_arm_previous=accepted
        return dict(positions=MappingProxyType(positions),oldest_observed_s=min(times),
                    latest_observed_s=max(latest),uncertainty_s=frame.uncertainty_s,
                    feedback_sequence=frame.sequence)

    def _observe(self):
        started=time.perf_counter_ns()
        _,model=self.bridge.observe_model(self._model_observation)
        self._model=model;self._feedback=self.bridge.state()
        emit(self,'model_feedback',model['feedback_sequence'],read_ms=(time.perf_counter_ns()-started)/1e6,
             oldest_observed_s=model['oldest_observed_s'],latest_observed_s=model['latest_observed_s'],
             clock_uncertainty_s=model['uncertainty_s'],positions=dict(model['positions']))
        return model

    def _state_permits_math(self):
        now=number(self.clock())
        if self.execution_requested:
            return self.bridge.gate.motion_ready(now)
        return not self.bridge.gate.rejected and self.bridge.gate.fresh(now)

    def _accept_action(self,msg):
        """Operator permissions only. Never SDK enable, calibration or homing."""
        action=msg.action
        action_id=getattr(msg,"action_id",0)
        if type(action_id) is not int or action_id<=self._action_id:
            raise ValueError("Old logical action")
        self._action_id=action_id
        if action=="stop":
            self._stop_latched=True;self._grip_mode=False
            self.stop("operator_stop")
            return True
        if action=="hold":
            self.stop("operator_hold")
            return True
        if action in ("release_left","release_right"):
            self.stop("controller_grip_released")
            return True
        if action not in ("calibrate","calibrate_grip","grip_prepare","enable"):
            raise ValueError("Requested action has no physical owner binding")
        capabilities=self._capabilities()
        if self.execution_requested and not capabilities["wrist_goal_control"]:
            raise ValueError("Actual owner qualification missing for logical permissions")
        self._observe()
        if not self._state_permits_math():
            raise ValueError("Measured SDK state inhibits logical arm permissions")
        if action in ("calibrate","calibrate_grip"):
            if not msg.head_tracked:
                raise ValueError("Tracked headset required for controller visual calibration")
            head=control_pose(msg.head)
            scale=number(msg.motion_scale)
            if not .1<=scale<=4.:
                raise ValueError("Explicit bounded controller calibration gain required")
            self.stop("operator_controller_calibration")
            self._calibrated=True
            self._calibration_sequence=msg.seq
            self._grip_mode=action=="calibrate_grip"
            self._stop_latched=False
            self._alignment=dict(head_origin=head["position_m"],head_rotation_xyzw=head["quaternion_xyzw"],
                                 motion_scale=scale,calibration_sequence=msg.seq)
        else:
            if not self._calibrated:
                raise ValueError("Controller calibration is required before arm permission")
            self._grip_mode=True;self._stop_latched=False
        self._reason="Controller mapping permission updated; SDK lifecycle unchanged."
        self._error=None
        return True

    def accept_control(self,msg,source_deadline_s,participant_epoch):
        """Input has already passed transport authentication/source/grab admission.

        Goals are cumulative absolute robot base-frame metres/XYZW. There is no
        replay queue, gain mapping, recovery rebase or frame conversion here.
        Unsupported head/base/torso/hand channels cannot reach the SDK.
        """
        with self._lock:
            if self._closed or participant_epoch!=self._session or self._session is None:
                raise ValueError("Wrong or closed participant epoch")
            started=time.perf_counter_ns()
            try:
                now=number(self.clock());deadline=number(source_deadline_s)
                if not now<deadline<=now+.250:
                    raise ValueError("Expired or excessive source deadline")
                emit(self,'control_begin',getattr(msg,'seq',0),execution_requested=self.execution_requested,
                     tool_profile=copy.deepcopy(getattr(self.kinematics,'tool_profile',None)),
                     runtime_epoch=self.runtime_epoch,operator_session=self._session,
                     client_epoch=getattr(msg,'client_epoch',''),
                     source_deadline_s=deadline,displayed_frame_id=getattr(msg,'displayed_frame_id',0),
                     logical_action=bool(getattr(msg,'action','')))
                if msg.protocol_version!=2:
                    raise ValueError("Protocol-2 source proof required")
                if msg.action:
                    return self._accept_action(msg)
                if type(msg.seq) is not int or msg.seq<=self._sequence:
                    raise ValueError("Old Cartesian sequence")
                self._sequence=msg.seq
                if not msg.wrist_targets_base_frame or not msg.wrist_targets_robot_frame:
                    raise ValueError("Explicit protocol-2 robot base-frame goals required")
                if (any(number(getattr(msg,name))!=0. for name in (
                        "camera_yaw_axis","camera_pitch_axis","base_forward_axis","base_turn_axis","torso_lift_axis"))
                        or msg.hand_control_enabled):
                    raise ValueError("Head, base, torso and hand execution are not bound")
                active=tuple(side for side in ("left","right") if getattr(msg,side+"_clutch"))
                if not msg.control_enabled or not active or number(msg.feedback_speed_scale)<=0.:
                    self.stop("clutch_or_feedback_hold")
                    return False
                if number(msg.feedback_speed_scale)>1.:
                    raise ValueError("Invalid feedback restriction")
                if any(not getattr(msg,side+"_tracked") for side in active):
                    raise ValueError("Selected controller tracking lost")
                capabilities=self._capabilities()
                if self.execution_requested and not capabilities["wrist_goal_control"]:
                    raise ValueError("Actual owner/path/stop/feedback/calibration/camera qualification missing")
                if self.execution_requested and (not self._calibrated or not self._grip_mode or self._stop_latched):
                    raise ValueError("Calibrated controller-grip permission required")
                if self.execution_requested:
                    self._verify_camera_observation(msg)
                model=self._observe()
                if not self._state_permits_math():
                    raise ValueError("Measured SDK state inhibits arm motion")
                measured=dict(model["positions"])
                # Inactive arms hold their measured pose; both-arm SDK path is still admitted.
                goals=self.kinematics.pose_values(measured)
                for side in active:
                    goals[side]=control_pose(getattr(msg,side+"_wrist_target"))
                solved=self.kinematics.solve(measured,goals,active)
                self._last_ik=solved
                emit(self,'ik_result',msg.seq,active_sides=list(active),goals=goals,
                     converged=solved['converged'],iterations=solved.get('iterations'),
                     solve_ms=solved.get('solve_ns',0)/1e6,errors=solved.get('errors'),
                     joint_goal=solved['positions'])
                if not solved["converged"] or solved["positions"] is None:
                    self.stop("unresolved_ik")
                    return False
                if number(self.clock())>=deadline:
                    raise ValueError("IK exhausted source deadline")
                if self.execution_requested:
                    # Feedback restriction below one requires owner trajectory admission,
                    # rather than adding another independent trajectory smoother here.
                    self.bridge.submit(self._session,msg.seq,solved["positions"],deadline,
                                       speed_scale=msg.feedback_speed_scale)
                    self._reason="Accepted owner-validated wrist goal."
                else:
                    self._reason="Shadow IK resolved. No physical target submitted."
                self._error=None
                emit(self,'control_result',msg.seq,accepted=True,execution_requested=self.execution_requested,
                     processing_ms=(time.perf_counter_ns()-started)/1e6,reason=self._reason)
                return True
            except Exception as exc:
                self._error=type(exc).__name__
                emit(self,'control_rejected',msg.seq,error=self._error,
                     processing_ms=(time.perf_counter_ns()-started)/1e6)
                self.stop("cartesian_input_or_observation_rejected")
                raise

    def stop(self,reason="operator_stop"):
        with self._lock:
            if self.execution_requested:
                self.bridge.stop(reason)
            if reason in ("operator_stop","operator_disconnected","operator_session_changed",
                          "physical_room_disconnected","physical_transport_closed"):
                self._grip_mode=False
                self._stop_latched=reason=="operator_stop"
            self._reason=reason
            emit(self,'runtime_hold',self._sequence,reason=reason,execution_requested=self.execution_requested)

    def snapshot(self):
        with self._lock:
            try:
                model=self._observe();capabilities=self._capabilities()
                if self.registration_source is None:
                    capabilities["camera_registration"]=False
                    capabilities["wrist_goal_control"]=False
                poses=self.kinematics.pose_values(dict(model["positions"]))
                now=number(self.clock())
                hands={}
                for side,p in poses.items():
                    pose=pose_values(p["position_m"],p["quaternion_xyzw"])
                    hands[side]=dict(position=pose["position_m"],rotation_xyzw=pose["quaternion_xyzw"],
                                     observed_s=model["oldest_observed_s"],
                                     age_upper_s=max(0.,now-model["oldest_observed_s"]+model["uncertainty_s"]))
                measured=self._feedback
            except Exception as exc:
                self._error=type(exc).__name__;self.stop("model_feedback_unavailable")
                capabilities=dict(version=1,**dict.fromkeys(QUALIFICATIONS,False),wrist_goal_control=False)
                hands={};model=None;measured=None
            camera_observed=False
            if self.registration_source is not None:
                latest=self.registration_source.latest(now=number(self.clock()))
                camera_observed=bool(isinstance(latest,dict) and self.registration_binding and
                    all(latest.get(key)==value for key,value in self.registration_binding.items()))
            eligible=bool(capabilities["wrist_goal_control"] and measured and measured["motion_ready"]
                          and camera_observed and not self._closed)
            return dict(source_kind="physical_robot",simulation_only=False,runtime_epoch=self.runtime_epoch,
                        tool_profile=copy.deepcopy(getattr(self.kinematics,'tool_profile',None)),
                        registration_binding=copy.deepcopy(self.registration_binding),
                        protocol_version=2,model_sha256=self.bridge.reader.profile.model_sha256,
                        capabilities=capabilities,physical_control_eligible=eligible,
                        measured_robot_feedback_qualified=bool(model and capabilities["measured_feedback"]),
                        physical_extrinsics_qualified=capabilities["camera_registration"],
                        camera_pose_qualified=capabilities["camera_registration"],
                        camera_observation_fresh=camera_observed,
                        arm_pose_qualified=capabilities["calibration"] and bool(hands),
                        control_active=bool(self.execution_requested and measured and measured["active"]),
                        robot_connected=bool(model),actuator_enabled=bool(measured and self.bridge.gate.frame.enabled),
                        enabled=bool(eligible and self._grip_mode and not self._stop_latched),
                        motion_mode="live" if eligible and self._grip_mode and not self._stop_latched else "hold",
                        calibrated=self._calibrated,grip_mode=self._grip_mode,stop_latched=self._stop_latched,
                        action_ack_id=self._action_id,calibration_sequence=self._calibration_sequence,
                        alignment=dict(self._alignment) if self._alignment is not None else None,
                        reason=self._reason,
                        error=self._error,sequence=self._sequence,hands=hands,
                        feedback_sequence=model["feedback_sequence"] if model else None,
                        feedback_observed_s=model["oldest_observed_s"] if model else None,
                        observation_time_s=model["oldest_observed_s"] if model else None,
                        feedback_uncertainty_s=model["uncertainty_s"] if model else None,
                        joints=measured["joints"] if measured else {},
                        mode="executing_owner" if self.execution_requested else "shadow_no_actuation",
                        last_ik=self._last_ik,
                        diagnostics=self.diagnostics.status() if self.diagnostics is not None else None)

    def close(self):
        with self._lock:
            try:
                if self.execution_requested:self.bridge.close()
            finally:self._closed=True
