"""Loopback bridge to the isolated, actuator-driven C-arm simulation."""
import json
import logging
import queue
import secrets
import threading
import time
from urllib.parse import urlsplit

import httpx
from websockets.sync.client import connect
from .gateway import FeatherGateway
from .generated.state_pb2 import StateMessage

log = logging.getLogger(__name__)


class MuJoCoGateway(FeatherGateway):
    simulation_only = True

    def __init__(self, url, session_id):
        parsed = urlsplit(url)
        if parsed.scheme != "ws" or parsed.hostname not in ("127.0.0.1", "localhost"):
            raise ValueError("MuJoCo control must use a loopback websocket")
        self.url = url
        self.http_url = f"http://{parsed.netloc}"
        self.session_id = session_id
        self._control_session = secrets.token_hex(16)
        self._operator_sid = ""
        self._status = dict(sequence=-1, enabled=False, lease="", reason="Connecting simulation")
        self._lock = threading.RLock()
        self._exchange_lock = threading.RLock()
        self._control_epoch = 0
        self._deadlines = {}
        self._queue = queue.Queue(maxsize=1)
        self._quit = threading.Event()
        self._reset = threading.Event()
        self._hold_pending = threading.Event()
        self._connected = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @staticmethod
    def _pose(value, tracked, clutch=False):
        return dict(position=[value.x_m, value.y_m, value.z_m],
                    rotation_xyzw=[value.qx, value.qy, value.qz, value.qw],
                    tracked=tracked, clutch=clutch)

    def apply_control(self, msg):
        # Drop queued old pose samples. Actions are sent reliably by the client;
        # action frames use the same sequence and lease validation as poses.
        with self._lock:
            self._queue_control_locked(msg)

    def set_source_deadline(self, sequence, deadline):
        with self._lock:
            self._deadlines[sequence]=deadline
            if len(self._deadlines)>128:
                self._deadlines.pop(next(iter(self._deadlines)))

    def action_ack(self):
        with self._lock:
            return int(self._status.get('action_ack_id',0))

    def _queue_control_locked(self, msg):
        frame = dict(_gateway_epoch=self._control_epoch, session=self._control_session, lease=msg.lease_id, sequence=msg.seq,
                     sample_time_s=msg.sample_time_s, convention=msg.coordinate_frame,
                     action=msg.action, source=msg.source or "livekit-unspecified",
                     motion_scale=msg.motion_scale or 1., wrist_targets_robot_frame=msg.wrist_targets_robot_frame,
                     camera_teleop=msg.camera_teleop,wrist_targets_base_frame=msg.wrist_targets_base_frame,
                     camera_yaw_axis=msg.camera_yaw_axis,camera_pitch_axis=msg.camera_pitch_axis,
                     base_forward_axis=msg.base_forward_axis,base_turn_axis=msg.base_turn_axis,
                     torso_lift_axis=msg.torso_lift_axis,
                     left_closure=msg.left_closure,right_closure=msg.right_closure,hand_control_enabled=msg.hand_control_enabled,
                     left_target=self._pose(msg.left_wrist_target, True),right_target=self._pose(msg.right_wrist_target, True),
                     left=self._pose(msg.left_hand, msg.left_tracked, msg.left_clutch),
                     right=self._pose(msg.right_hand, msg.right_tracked, msg.right_clutch),
                     head=self._pose(msg.head, msg.head_tracked))
        if msg.protocol_version==2:
            frame.update(protocol_version=2, source_deadline_s=self._deadlines.pop(msg.seq,0.),
                         client_epoch=msg.client_epoch, action_id=msg.action_id,
                         control_generation=msg.control_generation,calibration_revision=msg.calibration_revision,
                         displayed_frame_id=msg.displayed_frame_id,displayed_capture_time_s=msg.displayed_capture_time_s,
                         feedback_speed_scale=msg.feedback_speed_scale,left_grab_id=msg.left_grab_id,right_grab_id=msg.right_grab_id)
        try:
            self._queue.put_nowait(frame)
        except queue.Full:
            # Never drop a pending Calibrate/Stop in favor of a pose.
            try:
                pending = self._queue.get_nowait()
            except queue.Empty:
                # The worker consumed it between put and get. This is the only
                # producer holds the lock, so the empty slot is available.
                self._queue.put_nowait(frame)
                return
            # A temporary hold must never replace an explicit operator Stop.
            urgent = frame.get("action") in ("stop", "hold")
            selected = pending if pending.get("action") == "stop" and frame.get("action") != "stop" else frame if urgent else pending if pending.get("action") else frame
            self._queue.put_nowait(selected)

    def _cancel_pending_locked(self):
        # Also invalidate a frame already selected by the worker, before it
        # acquired the exchange lock. Queue draining alone cannot cancel it.
        self._control_epoch += 1
        while True:
            try: self._queue.get_nowait()
            except queue.Empty: break

    def safe_stop(self):
        with self._lock:
            self._cancel_pending_locked()
            self._status["enabled"] = False
            self._status["reason"] = "LiveKit hold. Waiting for fresh feedback."
        # Never perform HTTP or wait for a socket reply on LiveKit's media loop.
        # The dedicated bridge worker delivers the hold; the robot-local source
        # expiry remains independent if that worker or its connection stalls.
        self._hold_pending.set()

    def _flush_hold(self):
        if not self._hold_pending.is_set():return
        self._hold_pending.clear()
        with self._exchange_lock:
            try:
                httpx.post(self.http_url + "/hold", headers={"x-simulation-control": "1"}, timeout=.5).raise_for_status()
            except Exception as exc:
                log.warning("Simulation stop unavailable: %s", type(exc).__name__)
                # The independent simulation 250 ms watchdog remains active.
            with self._lock:
                self._status["enabled"] = False
                self._status["reason"] = "LiveKit hold. Waiting for fresh feedback."

    def get_state(self):
        with self._lock:
            status = dict(self._status)
            status['operator_sid'] = self._operator_sid
            return StateMessage(robot_connected=self._connected,
                                control_active=bool(status.get("enabled")), actuator_enabled=False,
                                simulation_only=True, simulation_status_json=json.dumps(status),
                                error_flags="" if self._connected else "simulation_disconnected")

    @staticmethod
    def observed_without_renewal(observed, issued):
        # HTTP observations must not give an old nonce a newer issue time.
        result=dict(observed)
        result['observation_time_s']=observed.get('server_time_s',0.)
        result['lease']=issued.get('lease','')
        result['server_time_s']=issued.get('server_time_s',0.)
        return result

    def begin_operator_session(self, operator_sid):
        # A fresh LiveKit participant starts its sequence counter at zero.
        # Reconnect the isolated simulator to invalidate old leases/calibration.
        # Wait for any old reply before clearing status. The worker must not
        # publish an old observation after the new operator has been bound.
        with self._exchange_lock:
            with self._lock:
                self._cancel_pending_locked()
                self._control_session = secrets.token_hex(16)
                self._operator_sid = operator_sid
                self._status = dict(sequence=-1, enabled=False, lease="", reason="New operator; connecting simulation")
                self._deadlines.clear()
                self._connected = False
            self._reset.set()

    def _run(self):
        while not self._quit.is_set():
            try:
                self._reset.clear()
                with httpx.Client(timeout=.5) as observer, connect(self.url, open_timeout=3, max_size=65536) as ws:
                    with self._exchange_lock:
                        ws.send(json.dumps(dict(type="hello", session=self._control_session)))
                        with self._lock:
                            self._status = json.loads(ws.recv(timeout=.5)); self._connected = True
                    while not self._quit.is_set() and not self._reset.is_set():
                        self._flush_hold()
                        try: frame = self._queue.get(timeout=1/60)
                        except queue.Empty:
                            # Keep measured poses and tracking freshness honest
                            # while no operator sends data. HTTP mints no exposed lease.
                            with self._exchange_lock:
                                if self._reset.is_set(): break
                                observed = observer.get(self.http_url + "/status").json()
                                with self._lock:
                                    self._status = self.observed_without_renewal(observed,self._status)
                            continue
                        with self._exchange_lock:
                            if self._reset.is_set() or self._quit.is_set(): break
                            with self._lock:
                                epoch=frame.pop('_gateway_epoch')
                                if epoch != self._control_epoch:
                                    continue
                            ws.send(json.dumps(frame))
                            response = json.loads(ws.recv(timeout=.5))
                            with self._lock:
                                if epoch==self._control_epoch:self._status = response
            except Exception as exc:
                log.warning("Simulation connection lost: %s: %.160s", type(exc).__name__, str(exc))
            finally:
                self._connected = False
                self.safe_stop()
                self._flush_hold()
            self._quit.wait(.2)

    def close(self):
        self._quit.set(); self.safe_stop(); self._thread.join(2)
