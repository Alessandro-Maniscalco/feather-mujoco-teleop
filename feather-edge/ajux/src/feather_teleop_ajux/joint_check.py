"""Supervised joint commissioning inside an existing SDK owner.

No SDK import, construction, lifecycle or default hardware limits. A browser
Freeze requests the owner's accepted supporting stop, never disable/home.
"""
from __future__ import annotations

import dataclasses
import math
import secrets
import threading
import time
import uuid

from .runtime_diagnostics import RuntimeDiagnostics
from .sdk020_bridge import digest
from .site_contract import number

JOINT_GATES = ('owner_qualified', 'path_qualified', 'stop_qualified', 'measured_feedback')


@dataclasses.dataclass(frozen=True)
class CheckOptions:
    # These restrict the supplied site caps; they are not motor parameters.
    speed_scale: float = .10
    tolerance_rad: float = math.radians(.5)
    settled_velocity_rad_s: float = math.radians(.5)
    dwell_s: float = .25
    phase_timeout_s: float = 15.
    browser_timeout_s: float = .20
    tick_s: float = .02

    def __post_init__(self):
        caps = dict(speed_scale=.25, tolerance_rad=math.radians(.5),
                    settled_velocity_rad_s=math.radians(.5), dwell_s=1.,
                    phase_timeout_s=30., browser_timeout_s=.25, tick_s=.025)
        for key, cap in caps.items():
            value = number(getattr(self, key))
            if not 0 < value <= cap:
                raise ValueError('Invalid commissioning restriction: ' + key)
            object.__setattr__(self, key, value)


class JointCheck:
    """Seven left joints, each +5deg, baseline, -5deg, baseline.

    Every phase must settle in measured feedback before advancing. All other
    joints retain their captured baseline; unexpected movement inhibits the
    trial. All endpoints are checked up front, never silently clipped. The
    native bridge still admits every executed/braking path and source expiry.
    An execution pass is in-memory evidence for this same owner, not authority
    reconstructed from an editable JSON file.
    """
    amplitude_rad = math.radians(5.)

    def __init__(self, bridge, qualifications, *, execute=False, site_id,
                 tool_sha256, directory, geometry=None, visual_model=None, options=None):
        if type(execute) is not bool or not callable(qualifications):
            raise TypeError('Explicit mode and live qualification export required')
        if not isinstance(site_id, str) or not site_id:
            raise ValueError('Explicit site/owner boot identity required')
        if len(tool_sha256) != 64 or any(c not in '0123456789abcdef' for c in tool_sha256):
            raise ValueError('Actual tool-profile fingerprint required')
        self.bridge, self.qualifications = bridge, qualifications
        self.execute, self.site_id, self.tool_sha256 = execute, site_id, tool_sha256
        self.geometry, self.options = geometry, options or CheckOptions()
        self.visual_model = visual_model
        if visual_model is not None and visual_model.model_sha256 != bridge.reader.profile.model_sha256:
            raise ValueError('Visual URDF must match the joint-control model')
        self.profile = bridge.reader.profile
        self.profile_sha256 = digest(dataclasses.asdict(self.profile))
        self.run_id = uuid.uuid4().hex
        self.session = 'joint-check-' + self.run_id
        self.token = secrets.token_urlsafe(32)
        self.lock = threading.RLock()
        self.freeze_event = threading.Event()
        self.diagnostics = RuntimeDiagnostics(directory)
        self.previous_diagnostics = bridge.diagnostics
        bridge.diagnostics = self.diagnostics
        self.status, self.reason = 'idle', ''
        self.baseline, self.target, self.measured = {}, {}, {}
        self.steps, self.results = [], []
        self.index = self.sequence = 0
        self.last_browser = -math.inf
        self.phase_started = self.within_since = None
        self.completed = False
        self.passed_at_s = None
        self.preview_points = None
        self.external_freeze = None
        self.closed = False
        self._log('check_created', execute=execute, site_id=site_id,
                  model_sha256=self.profile.model_sha256,
                  profile_sha256=self.profile_sha256, tool_sha256=tool_sha256,
                  sdk_source_sha256=bridge.sdk_source_sha256,
                  visual_manifest=visual_model.manifest if visual_model is not None else None,
                  options=dataclasses.asdict(self.options))

    def _log(self, event, **fields):
        try:stamp=number(self.bridge.clock())
        except Exception:
            stamp=None
            fields['robot_clock_failed']=True
        self.diagnostics.record(event, self.sequence, run_id=self.run_id,
                                robot_time_s=stamp, **fields)

    def heartbeat(self):
        with self.lock:
            self.last_browser = number(self.bridge.clock())

    def _qualified(self):
        export = self.qualifications()
        if not isinstance(export, dict) or export.get('version') != 1:
            raise ValueError('Missing live owner qualification')
        if any(export.get(k) is not True for k in JOINT_GATES):
            raise ValueError('Owner/path/Freeze/feedback qualification incomplete')

    def start(self):
        with self.lock:
            if self.closed or self.status != 'idle' or self.freeze_event.is_set():
                raise ValueError('Trial cannot restart; create a new reviewed run')
            self.bridge.observe()
            state = self.bridge.state()
            if state['active'] or state['fault']:
                raise ValueError('Owner is active or faulted')
            if self.execute:
                self._qualified()
                if not callable(self.geometry):
                    raise ValueError('Approved URDF expected-motion preview required')
                if not state['motion_ready']:
                    raise ValueError('Enabled, gravity-supported, fresh target mode required')
                if any(abs(j['velocity_rad_s'])>self.options.settled_velocity_rad_s for j in state['joints'].values()):
                    raise ValueError('Both arms must be stationary before capturing the trial baseline')
                if self.bridge.clock() - self.last_browser >= self.options.browser_timeout_s:
                    raise ValueError('Fresh browser heartbeat required')
                logging=self.diagnostics.status()
                if not logging['writer_alive'] or logging['dropped'] or logging['record_errors']:
                    raise ValueError('Recording must be alive before commissioning')
            self.baseline = {k: v['position_rad'] for k, v in state['joints'].items()}
            left = [j for j in self.profile.joints if j.side == 'left']
            steps = []
            for joint in left:
                for delta in (self.amplitude_rad, 0., -self.amplitude_rad, 0.):
                    goal = self.baseline[joint.name] + delta
                    if not joint.lower <= goal <= joint.upper:
                        raise ValueError('Full +/-5 degree trial crosses joint limit: ' + joint.name)
                    steps.append(dict(joint=joint.name, delta_rad=delta, goal_rad=goal))
            self.steps, self.target = steps, dict(self.baseline)
            self.measured = state['joints']
            self._preview()
            if self.execute:
                self.bridge.bind_session(self.session)
                self.bridge.start_watchdog()
            self.status = 'running' if self.execute else 'shadow_preview'
            self.phase_started = self.bridge.clock()
            self._set_phase()
            self._log('check_start', baseline_rad=self.baseline, steps=self.steps)

    def _set_phase(self):
        step = self.steps[self.index]
        self.target = dict(self.baseline)
        self.target[step['joint']] = step['goal_rad']
        self.phase_started = self.bridge.clock()
        self.within_since = None
        self._log('phase_start', phase=self.index, **step)

    def preview_next(self):
        with self.lock:
            if self.execute or self.status != 'shadow_preview':
                raise ValueError('Preview advance is available only without actuation')
            self.index = (self.index+1) % len(self.steps)
            self._set_phase()
            self._preview()

    def _preview(self):
        if self.geometry is None or not self.measured or not self.target:
            return
        positions = {n: v['position_rad'] for n, v in self.measured.items()}
        points = dict(measured=self.geometry(positions), expected=self.geometry(self.target))
        for line in points.values():
            if not isinstance(line, list) or not 2 <= len(line) <= 32:
                raise ValueError('Invalid expected-motion geometry')
            for point in line:
                if len(point) != 3 or any(not math.isfinite(number(v)) for v in point):
                    raise ValueError('Invalid expected-motion point')
        self.preview_points = points

    def freeze(self, reason='browser_freeze'):
        # Set before taking any lock so a pending tick cannot submit afterward.
        self.freeze_event.set()
        with self.lock:
            self.completed = False
            try:
                if self.external_freeze is not None:
                    self.external_freeze(reason)
                if self.execute:
                    self.bridge.stop(reason)
                self.status, self.reason = 'frozen', reason
                self._log('freeze_requested', reason=reason)
            except Exception:
                self.status, self.reason = 'fault', 'supporting_stop_failed_outcome_unknown'
                self._log('freeze_failed', reason=self.reason)
                raise

    def tick(self):
        with self.lock:
            if self.closed:
                return
            try:
                started = time.perf_counter_ns()
                self.bridge.observe()
                state = self.bridge.state()
                self.measured = state['joints']
                if self.status != 'teleop_handoff':
                    self._preview()
                self._log('check_sample', state=state, target_rad=self.target if self.status!='teleop_handoff' else None,
                          phase=self.index, observe_ns=time.perf_counter_ns()-started,
                          logging=self.diagnostics.status())
                if self.status != 'running':
                    return
                now = self.bridge.clock()
                if self.freeze_event.is_set():
                    self.freeze('pending_freeze')
                    return
                if now - self.last_browser >= self.options.browser_timeout_s:
                    raise ValueError('browser_lost')
                self._qualified()
                if not state['motion_ready'] or state['fault']:
                    raise ValueError('feedback_or_owner_inhibited')
                logging=self.diagnostics.status()
                if not logging['writer_alive'] or logging['dropped'] or logging['record_errors']:
                    raise ValueError('recording_failed')
                step = self.steps[self.index]
                for name, initial in self.baseline.items():
                    if name != step['joint'] and abs(self.measured[name]['position_rad']-initial) > self.options.tolerance_rad:
                        raise ValueError('non_test_joint_moved: ' + name)
                if now - self.phase_started >= self.options.phase_timeout_s:
                    raise ValueError('phase_timeout')
                error = abs(self.measured[step['joint']]['position_rad']-step['goal_rad'])
                velocity = abs(self.measured[step['joint']]['velocity_rad_s'])
                settled = error <= self.options.tolerance_rad and velocity <= self.options.settled_velocity_rad_s
                if not settled:
                    self.within_since = None
                elif self.within_since is None:
                    self.within_since = now
                elif now-self.within_since >= self.options.dwell_s:
                    self.results.append(dict(step, phase=self.index, error_rad=error,
                                             duration_s=now-self.phase_started))
                    self._log('phase_pass', **self.results[-1])
                    self.index += 1
                    if self.index == len(self.steps):
                        self.bridge.stop('joint_check_complete')
                        self.status, self.completed = 'passed', True
                        self.passed_at_s = now
                        self._log('check_pass', results=self.results)
                        return
                    self._set_phase()
                self.sequence += 1
                if not self.freeze_event.is_set():
                    # Fresh robot-local test intent, not a refreshed remote packet.
                    self.bridge.submit(self.session, self.sequence, self.target,
                                       self.bridge.clock()+.25, speed_scale=self.options.speed_scale)
            except Exception as exc:
                self.freeze(str(exc))
                if self.status != 'fault':
                    self.status = 'fault'

    def snapshot(self):
        with self.lock:
            return dict(run_id=self.run_id, status=self.status, reason=self.reason,
                        execution_requested=self.execute, phase=self.index, phases=len(self.steps),
                        step=self.steps[self.index] if self.index < len(self.steps) else None,
                        baseline_rad=self.baseline, target_rad=self.target if self.status!='teleop_handoff' else {}, measured=self.measured,
                        geometry=self.preview_points, logging=self.diagnostics.status(), results=self.results,
                        visual_positions=self.visual_model.positions({n:v['position_rad'] for n,v in self.measured.items()}) if self.visual_model is not None and self.measured else None,
                        physical_pass=self.execute and self.completed, passed_at_s=self.passed_at_s)

    def require_pass(self, runtime, *, site_id, tool_sha256):
        with self.lock:
            if (self.closed or not self.execute or not self.completed or self.status != 'passed'
                    or runtime.bridge is not self.bridge or site_id != self.site_id
                    or tool_sha256 != self.tool_sha256
                    or digest(dataclasses.asdict(runtime.bridge.reader.profile)) != self.profile_sha256):
                raise ValueError('Completed physical trial from this exact owner/tool required')
            self._qualified()
            runtime.bridge.observe()
            state = runtime.bridge.state()
            if state['active'] or not state['motion_ready'] or state['fault']:
                raise ValueError('Owner must be fresh, supported and idle before teleop')

    def close(self):
        with self.lock:
            if self.closed:
                return
            try:
                if self.execute:
                    self.bridge.stop('joint_check_shutdown')
                self._log('check_end', summary=self.snapshot())
            finally:
                self.bridge.diagnostics = self.previous_diagnostics
                self.diagnostics.close()
                self.closed = True


def geometry_from_kinematics(kinematics, non_arm_positions):
    """URDF FK preview. No visual geometry is used as trajectory admission.

    Use a dedicated preview kinematics instance, not an executing solver's data.
    non_arm_positions must return the current coherent source-timed model
    positions from the approved observer, never guessed neutral values.
    """
    def geometry(arm_positions):
        measured = dict(non_arm_positions())
        measured.update(arm_positions)
        poses = kinematics.pose_values(measured)
        points = [kinematics.data.oMi[kinematics.model.getJointId(n)].translation.tolist()
                  for n in kinematics.arm_names['left']]
        return points + [poses['left']['position_m']]
    return geometry
