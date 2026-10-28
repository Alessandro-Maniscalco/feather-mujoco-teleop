"""Sole-owner Enable and approved finite Disable lifecycle.

This owns operation permission, not trajectory generation. The containing
reference owner must brake on abort, validate every park segment, and adopt the
measured hold on Enable. No request/ACK implies arrival or physical stability.
"""
from dataclasses import dataclass
import numpy as np
from .body_plant import BodyPlant
from .domain import Supervisor
from .motion import JointState
from .y_gesture import EnableDisableRequest

PARK_MAX_NS=20_000_000_000
PARK_REST_NS=100_000_000


@dataclass(frozen=True)
class ParkOperation:
    request: EnableDisableRequest
    participant_id: str
    admitted_context: tuple
    continuity: tuple
    admitted_ns: int
    deadline_ns: int


class BodyOperations:
    def __init__(self,supervisor,plant,*,diagnostic_motor_off=False):
        if (type(supervisor) is not Supervisor or type(plant) is not BodyPlant or
                not supervisor.require_enable or supervisor.model_hash!=plant.model.identity or
                supervisor.operator_enabled or plant.support_enabled):
            raise ValueError('disabled_matching_sole_body_owner_required')
        if type(diagnostic_motor_off)is not bool:raise ValueError("explicit_diagnostic_motor_off")
        self.diagnostic_motor_off=diagnostic_motor_off
        self.supervisor,self.plant=supervisor,plant
        self.phase='disabled';self.operation=None;self.reason='startup_disabled'
        self.last_now_ns=-1;self.generation=0
        self._rest_since=None;self._last_revision=-1;self._rest_simulation=None
        self.hold_origin=None

    def context(self):
        s=self.supervisor
        return (s.session_epoch,s.source_clock_epoch,s.stop_generation,
                s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision)

    def _healthy(self,now_ns):
        s=self.supervisor
        return bool(s.connected and not s.stop_latched and s.healthy and s.focused and
            s.clock_valid and all(c.tracked for c in s.channels.values()) and
            not any(s._feedback_reason(name,now_ns) for name in s.channels) and
            s._video_reason(s.presentation,now_ns) is None)

    @staticmethod
    def _continuity(value):
        if type(value) is not tuple or len(value)!=3 or any(type(v) is not int or v<0 for v in value):
            raise ValueError('original_focus_and_both_tracking_generations_required')
        return value

    def _time(self,now_ns):
        if type(now_ns) is not int or not 0<=now_ns<=(1<<63)-1 or now_ns<self.last_now_ns:
            raise ValueError('monotonic_body_operation_time_required')
        self.last_now_ns=now_ns

    @property
    def parking(self):return self.phase=='parking'

    def request(self,request,now_ns,*,eligible,continuity,post_support_check=None):
        """Called only after authenticated original-clock gesture admission."""
        self._time(now_ns);continuity=self._continuity(continuity)
        if type(eligible) is not bool:raise ValueError('explicit_current_operation_health_required')
        if post_support_check is not None and not callable(post_support_check):raise ValueError('explicit_support_check_required')
        s,p=self.supervisor,self.plant
        if (type(request) is not EnableDisableRequest or request.kind not in ('enable','disable') or
                request.recognized_ns!=now_ns or request.context!=self.context() or
                not eligible or not self._healthy(now_ns) or self.parking or
                s.model_hash!=p.model.identity):return False
        if request.kind=='enable':
            if self.diagnostic_motor_off:
                self.reason='diagnostic_chart_enable_unavailable';return False
            if not s.enable_ready(now_ns):return False
            # An aborted park keeps support. Re-enable freezes actual state
            # without cycling gains or restoring its old park target.
            if not (p.freeze_supported_hold() if p.support_enabled else p.enable_support()):return False
            if post_support_check is not None and not post_support_check():
                self.phase='supported_hold';self.reason='enable_original_expired'
                return False
            if not s.enable_operation(s.owner,s.session_epoch,now_ns,support_enabled=p.support_enabled):
                self.phase='supported_hold';self.reason='enable_admission_rejected'
                return False
            self.hold_origin=(JointState.create(p.data.qpos[p.body_qids]),
                              JointState.create(p.data.qpos[p.wheel_qids]))
            self.phase='enabled';self.reason='measured_support_enabled';self.operation=None
            self.generation+=1;self._clear_rest()
            return True
        if not s.operator_enabled or not p.support_enabled:return False
        if not s.disable_operation(s.owner,s.session_epoch,now_ns):return False
        self.operation=ParkOperation(request,s.owner,self.context(),continuity,
                                     now_ns,now_ns+PARK_MAX_NS)
        self.phase='parking';self.reason='finite_park_admitted'
        self.generation+=1;self._clear_rest()
        return True

    def _clear_rest(self):
        self._rest_since=None;self._rest_simulation=None;self._last_revision=-1

    def abort(self,reason,now_ns):
        """Withdraw park permission; the reference owner executes its brake."""
        self._time(now_ns)
        if not self.parking:return False
        if type(reason) is not str or not reason:raise ValueError('explicit_park_abort_reason_required')
        self.phase='supported_hold';self.reason=reason
        self.generation+=1;self._clear_rest()
        # Retain the original operation/deadline for diagnostics. It can never
        # be resumed by healthy input, a Y release, or another update.
        return True

    def check(self,now_ns,*,eligible,continuity):
        """Recheck permission without claiming another measured acquisition."""
        self._time(now_ns);continuity=self._continuity(continuity)
        if type(eligible) is not bool:raise ValueError('explicit_current_operation_health_required')
        if not self.parking:return False
        s,p,operation=self.supervisor,self.plant,self.operation
        if (not eligible or not self._healthy(now_ns) or s.operator_enabled or
                self.context()!=operation.admitted_context or s.owner!=operation.participant_id or
                continuity!=operation.continuity or not p.support_enabled or
                p.model.identity!=s.model_hash):
            self.abort('park_authority_or_health_lost',now_ns);return False
        if now_ns>=operation.deadline_ns:
            self.abort('park_deadline',now_ns);return False
        return True

    def update(self,now_ns,*,eligible,continuity,references_at_rest):
        if type(references_at_rest)is not bool:
            raise ValueError('explicit_current_operation_health_and_reference_rest_required')
        if not self.check(now_ns,eligible=eligible,continuity=continuity):return False
        s,p,operation=self.supervisor,self.plant,self.operation
        # No Y sample or ordinary-input age is consulted here: C10 approved
        # this finite local operation. Independent health remains mandatory.
        p.observe()
        at_park=np.all(abs(p.data.qpos[p.body_qids[:17]]-p.park_position[:17])<=p.limits.tracking_error[:17])
        if not references_at_rest or not at_park or not p._at_rest():
            self._clear_rest();return False
        # Both real owner time and independently advancing physics must
        # establish rest. Reacquiring an unchanged MjData cannot complete it.
        if p.revision<=self._last_revision:
            self._clear_rest();return False
        self._last_revision=p.revision
        if self._rest_since is None:
            self._rest_since=now_ns;self._rest_simulation=float(p.data.time)
            return False
        if (now_ns-self._rest_since<PARK_REST_NS or
                p.data.time-self._rest_simulation<PARK_REST_NS/1e9-1e-10):return False
        if not p.disable_at_park():
            self.abort('park_motor_disable_rejected',now_ns);return False
        self.phase='parked_disabled';self.reason='park_rest_and_zero_actuator_force_observed'
        self.generation+=1;self._clear_rest()
        return True
