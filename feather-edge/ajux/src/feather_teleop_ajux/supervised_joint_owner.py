"""Attended SDK-only left-arm commissioning, not a qualified teleop gateway.

Uses native gravity, Ruckig and Freeze. No automatic collision detection and no
claim of derivative-continuous emergency braking. Hardware construction lives
in the separate, explicitly invoked launcher.
"""
import math
import secrets
import threading
import time
import uuid
from collections import deque
from types import SimpleNamespace
from .runtime_diagnostics import RuntimeDiagnostics


class SupervisedJointOwner:
    execute = True
    display_label = 'REAL LEFT ARM: attended SDK test. No automatic collision detection. Other joints shown at illustrative zero.'

    def __init__(self, arm, limits, directory, *, visual_model=None,
                 lock=None, telemetry_lock=None, clock=time.monotonic):
        self.arm, self.limits, self.clock = arm, limits, clock
        self.lock = lock or threading.RLock()
        self.telemetry_lock = telemetry_lock or threading.RLock()
        self.options = SimpleNamespace(tick_s=.02)
        self.token, self.run_id = secrets.token_urlsafe(32), uuid.uuid4().hex
        self.visual_model = visual_model
        self.diagnostics = RuntimeDiagnostics(directory)
        self.status, self.reason = 'idle', 'Motors disabled. Start is deliberate.'
        self.target, self.baseline, self.measured = {}, {}, {}
        self.steps, self.results, self.index = [], [], 0
        self.last_browser = -math.inf
        self.phase_started = self.within_since = None
        self.request_start = False
        self.inhibit_native = False
        self.freeze_requested = threading.Event()
        self.by_joint = {m.config.urdf_joint_name: m for m in arm.motor_order}
        self.position_history = {j:deque() for j in self.by_joint}
        self.last_fault_log = -math.inf
        self.last_accuracy_log=-math.inf
        if len(self.by_joint) != 7 or set(self.by_joint) != set(limits):
            raise ValueError('Exactly seven mapped left joints required')

    def _read(self):
        now = self.clock()
        rows = {}
        with self.telemetry_lock:
            for joint, motor in self.by_joint.items():
                values, stamps = {}, {}
                for name, param in [('position_rad', motor.PARAMS.FB_POSITION),
                                    ('effort_nm', motor.PARAMS.FB_TORQUE),
                                    ('errors', motor.PARAMS.FB_ERRORS)]:
                    values[name] = float(motor.telemetry.get_latest_value(param))
                    stamps[name] = float(motor.telemetry.get_latest_timestamp(param))
                if not all(math.isfinite(x) for x in (*values.values(), *stamps.values())):
                    raise ValueError('Nonfinite measured feedback')
                age = now-min(stamps.values())
                if age > .25 or now-max(stamps.values()) < -.005:
                    raise ValueError('Feedback older than 250ms or clock invalid')
                if max(stamps.values())-min(stamps.values()) > .1:
                    raise ValueError('Feedback field skew exceeds 100ms')
                if values['errors'] != 0:
                    raise ValueError('SDK motor fault: '+joint)
                lo, hi, effort = self.limits[joint]
                if not lo <= values['position_rad'] <= hi:
                    raise ValueError('Measured joint outside source/calibration limits: '+joint)
                if abs(values['effort_nm']) > effort:
                    raise ValueError('Measured effort exceeds source cap: '+joint)
                # Raw velocity is diagnostic only, per explicit operator
                # request. Preserve motion checks using actual position/time.
                raw=float(motor.telemetry.get_latest_value(motor.PARAMS.FB_VELOCITY,default=float('nan')))
                history=self.position_history[joint]
                stamp=stamps['position_rad']
                if history and stamp < history[-1][0]:
                    raise ValueError('Position timestamp moved backwards')
                if history and stamp-history[-1][0] > .25:history.clear()
                if not history or stamp > history[-1][0]:history.append((stamp,values['position_rad']))
                while len(history)>2 and stamp-history[0][0]>.30:history.popleft()
                ready=len(history)>=4 and history[-1][0]-history[0][0]>=.15
                velocity=0.
                if ready:
                    # Least-squares slope rejects individual encoder steps.
                    ts=[t-history[0][0] for t,_ in history]
                    mean_t=sum(ts)/len(ts);mean_q=sum(q for _,q in history)/len(history)
                    velocity=sum((t-mean_t)*(q-mean_q) for t,(_,q) in zip(ts,history))/sum((t-mean_t)**2 for t in ts)
                values.update(velocity_rad_s=velocity,velocity_estimate_ready=ready,
                              raw_velocity_rad_s=raw if math.isfinite(raw) else None,
                              velocity_source='position_timestamp_regression')
                rows[joint] = dict(values, age_upper_s=max(0., age), field_times_s=stamps)
        self.measured = rows
        return rows

    def heartbeat(self):
        self.last_browser = self.clock()

    def start(self):
        with self.lock:
            if not self.can_start() or self.clock()-self.last_browser > .2:
                raise ValueError('New idle trial and fresh browser required')
            self.request_start = True

    def can_start(self):
        # A pre-test visibility/Freeze event cannot permanently trap a disabled
        # owner. Only a new explicit Start may leave this pre-test hold.
        eligible=self.status=='idle' or (self.status=='holding' and self.reason=='operator_freeze'
                                         and not self.arm._enabled and not self.steps)
        return bool(eligible and not self.request_start and len(self.measured)==7
                    and all(v['velocity_estimate_ready']
                            and abs(v['velocity_rad_s'])<=math.radians(.5)
                            and self.clock()-min(v['field_times_s'].values())<=.25
                            for v in self.measured.values()))

    def freeze(self, reason='operator_freeze'):
        # The SDK thread consumes this even if the HTTP tick loop stalls.
        self.reason = reason
        self.freeze_requested.set()

    def preview_next(self):
        raise ValueError('Physical test advances only after measured settling')

    def _hold(self, reason):
        self.request_start = False
        if self.arm._enabled:
            with self.telemetry_lock:
                cached = {j: float(m.telemetry.get_latest_value(m.PARAMS.FB_POSITION))
                          for j, m in self.by_joint.items()}
                finite = all(math.isfinite(v) for v in cached.values())
            if finite:
                self.arm.freeze(clean_parameters=False)
                self.target = cached
            else:
                # Native Freeze/gravity reads the cache. Never feed NaN into
                # them. Motor response to missing commands is not qualified.
                self.inhibit_native = True
                reason = 'PHYSICAL STOP REQUIRED: nonfinite SDK feedback'
        self.status, self.reason = 'holding', reason
        self.freeze_requested.clear()
        self.diagnostics.record('supporting_freeze', reason=reason,
                                target_rad=self.target, native_derivative_reset=True)

    def native_guard(self):
        """Called under the execution lock before each native SDK arm step."""
        if self.inhibit_native:return
        if self.freeze_requested.is_set():
            self._hold(self.reason)
        if self.arm._enabled:
            try:
                rows = self._read()
                if self.status in ('running','preparing'):
                    if self.status=='running' and not all(v['velocity_estimate_ready'] for v in rows.values()):
                        raise ValueError('Position velocity estimate warming up')
                    if self.clock()-self.last_browser > .2:
                        raise ValueError('browser_heartbeat_expired')
                    if any(abs(rows[j]['position_rad']-self.target[j]) > math.radians(8)
                           for j in self.target):
                        raise ValueError('excessive_joint_tracking_error')
                    if any(abs(v['velocity_rad_s']) > .10 for v in rows.values()):
                        raise ValueError('excessive_measured_velocity')
            except Exception as exc:
                if self.status != 'holding':
                    self._hold(str(exc))
                # Native Freeze is a best-effort hold on cached feedback. A
                # missing motor/firmware response requires the attended stop.

    def _send(self, target):
        positions = {self.by_joint[j].name: v for j, v in target.items()}
        before = self.clock()
        self.arm.set_targets(positions=positions)
        self.target = dict(target)
        self.diagnostics.record('sdk_target', phase=self.index, target_rad=self.target,
                                sdk_duration_s=self.clock()-before)

    def native_controls(self):
        controls={}
        for i,(j,m) in enumerate(self.by_joint.items()):
            row={name:getattr(m.config,name,None) for name in ('max_velocity','max_acceleration','max_jerk',
                                                              'max_torque','default_op_kp','default_op_kd')}
            for name,attribute in [('planned_position_rad','_last_ruckig_position_sent'),
                                   ('trajectory_velocity_cap','_ruckig_max_velocity'),
                                   ('trajectory_acceleration_cap','_ruckig_max_acceleration'),
                                   ('trajectory_jerk_cap','_ruckig_max_jerk')]:
                array=getattr(self.arm,attribute,None)
                if array is not None:row[name]=float(array[i])
            manual=getattr(self.arm,'_manual_targets',None)
            if manual is not None:row.update(kp=float(manual[i,0]),kd=float(manual[i,1]))
            controls[j]=row
        return controls

    def _begin(self):
        rows = self._read()
        if not all(v['velocity_estimate_ready'] for v in rows.values()):
            raise ValueError('Fresh position history required before enabling')
        if any(abs(v['velocity_rad_s']) > math.radians(.5) for v in rows.values()):
            raise ValueError('Arm must be stationary before enabling')
        baseline = {j: row['position_rad'] for j, row in rows.items()}
        steps = []
        for j in self.by_joint:
            lo, hi, _ = self.limits[j]
            if baseline[j]-math.radians(5) < lo or baseline[j]+math.radians(5) > hi:
                raise ValueError('Both ±5 degree endpoints unavailable: '+j)
            for delta in [math.radians(5), 0., -math.radians(5), 0.]:
                steps.append(dict(joint=j, delta_rad=delta))
        self.baseline, self.steps = baseline, steps
        # Seed both target and planner before any motor is enabled. Native
        # Enable calls Freeze; copied config already has the reduced caps.
        self.arm.clean_parameters()
        self._send(baseline)
        self.arm._set_current_ruckig_values(*self.arm._get_current_motor_values())
        self.arm.enable()
        self.status, self.reason = 'preparing', 'Holding baseline while fresh position history settles'
        self.request_start = False
        if self.freeze_requested.is_set() or self.clock()-self.last_browser > .2:
            self._hold('Stop or browser timeout during Enable')
            return
        self.phase_started, self.within_since = self.clock(), None

    def _advance_target(self):
        step = self.steps[self.index]
        target = dict(self.baseline)
        target[step['joint']] += step['delta_rad']
        self._send(target)
        self.phase_started, self.within_since = self.clock(), None

    def tick(self):
        with self.lock:
            try:
                if self.freeze_requested.is_set(): self._hold(self.reason)
                self._read()
                if self.status == 'blocked' and not self.arm._enabled and not self.steps:
                    self.status, self.reason = 'idle', 'Fresh feedback. Motors disabled.'
                if self.request_start: self._begin()
                if self.status=='preparing':
                    self.native_guard()
                    if self.status!='preparing':return
                    if self.clock()-self.phase_started>1:
                        self._hold('post_enable_stationarity_timeout');return
                    if all(r['velocity_estimate_ready'] and abs(r['velocity_rad_s'])<math.radians(.5)
                           for r in self.measured.values()):
                        self.status,self.reason='running','Native gravity compensation and low-speed targets'
                        self._advance_target()
                if self.status == 'running':
                    self.native_guard()
                    if self.status != 'running': return
                    now = self.clock()
                    if now-self.phase_started > 20:
                        self.reason='Waiting for measured target; target retained, not advanced'
                        if now-self.last_accuracy_log>=1:
                            self.diagnostics.record('target_not_reached',phase=self.index,
                                                    target_rad=self.target,measured=self.measured,
                                                    native_controls=self.native_controls())
                            self.last_accuracy_log=now
                    active=self.steps[self.index]['joint']
                    accurate=abs(self.measured[active]['position_rad']-self.target[active])<math.radians(.5)
                    acceptance=accurate and all(abs(self.measured[j]['position_rad']-self.target[j])<math.radians(2)
                                               for j in self.target if j!=active)
                    settled = acceptance and all(self.measured[j]['velocity_estimate_ready']
                                  and abs(self.measured[j]['velocity_rad_s']) < math.radians(.5)
                                  for j in self.target)
                    self.within_since = (self.within_since or now) if settled else None
                    if self.within_since is not None and now-self.within_since >= .25:
                        self.results.append(dict(self.steps[self.index], time_s=now,met_tolerance=accurate,
                                                 measured_rad={j:r['position_rad'] for j,r in self.measured.items()},
                                                 target_rad=dict(self.target)))
                        self.index += 1
                        if self.index == len(self.steps):
                            self._hold('28 measured endpoints complete; teleop qualification still separate')
                            self.status = 'complete'
                        else: self._advance_target()
                self.diagnostics.record('measured_state', status=self.status, reason=self.reason,
                                        phase=self.index, measured=self.measured, target_rad=self.target,
                                        native_controls=self.native_controls())
                log = self.diagnostics.status()
                if not log['writer_alive'] or log['dropped'] or log['record_errors']:
                    self._hold('diagnostic_writer_fault')
            except Exception as exc:
                self.request_start = False
                if self.arm._enabled: self._hold(str(exc))
                else: self.status, self.reason = 'blocked', str(exc)
                if self.clock()-self.last_fault_log>=1:
                    self.diagnostics.record('feedback_fault',reason=str(exc),motors_enabled=self.arm._enabled)
                    self.last_fault_log=self.clock()

    def snapshot(self):
        with self.lock:
            values = {j:r['position_rad'] for j,r in self.measured.items()}
            return dict(status=self.status, reason=self.reason, phase=self.index, phases=28,
                        step=self.steps[self.index] if self.index < len(self.steps) else None,
                        measured={j:dict(r,age_upper_s=max(0.,self.clock()-min(r['field_times_s'].values())))
                                  for j,r in self.measured.items()}, target_rad=self.target or values,
                        visual_positions=self.visual_model.positions(values) if self.visual_model else None,
                        run_id=self.run_id, results=self.results, logging=self.diagnostics.status(),
                        scope='attended SDK trial only; no automatic collision detection',
                        motors_enabled=self.arm._enabled,velocity_source='position_timestamp_regression',
                        can_start=self.can_start(),native_controls=self.native_controls())

    def close(self):
        self.freeze('display_shutdown')
