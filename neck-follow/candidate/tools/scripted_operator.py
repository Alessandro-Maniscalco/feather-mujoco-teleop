"""Qualification-only independent 60Hz virtual controller source.

Every sample is explicitly synthetic. This driver has no plant/domain access.
It publishes timestamped bounded protocol bytes; it cannot grant authority.
"""
from dataclasses import dataclass
from queue import Empty, Full, Queue
from threading import Event, Lock, Thread
import time

from teleop_v2.transport import WireIntent, encode_intent
from teleop_v2.mapping import GrabMapping, Pose


@dataclass(frozen=True)
class ChannelInput:
    robot_id: str
    participant_id: str
    stamp: object
    goal: object
    enabled: bool

    def goal_at(self, source_ns):
        return self.goal

    def enabled_at(self, source_ns):
        return self.enabled


@dataclass(frozen=True)
class ChannelTrajectory:
    """Synthetic controller motion evaluated at its original source sample.

    The immutable mapping starts at the accepted acquisition ACK. The owner
    supplies lifecycle state; this source has no plant or authority access.
    """
    robot_id: str
    participant_id: str
    stamp: object
    mapping: GrabMapping
    start_ns: int
    pattern: str
    enabled: bool
    pause_window_ns: tuple[int, int] | None = None

    def __post_init__(self):
        if not isinstance(self.mapping, GrabMapping):
            raise ValueError("immutable acknowledged mapping required")
        if type(self.start_ns) is not int or self.start_ns < 0:
            raise ValueError("original acquisition time required")
        if self.pattern not in ("step", "z-ramp", "motion-course"):
            raise ValueError("declared synthetic waveform required")
        if type(self.enabled) is not bool:
            raise ValueError("explicit lifecycle state required")
        if self.pause_window_ns is not None:
            window=self.pause_window_ns
            if (type(window) is not tuple or len(window)!=2 or
                    any(type(t) is not int or not 0<=t<(1<<63) for t in window) or
                    not 0<window[1]-window[0]<=1_000_000_000):
                raise ValueError("one bounded original-clock pause window required")

    def enabled_at(self, source_ns):
        window=self.pause_window_ns
        return self.enabled and (window is None or not window[0]<=source_ns<window[1])

    def goal_at(self, source_ns):
        if type(source_ns) is not int or source_ns < self.start_ns:
            raise ValueError("controller sample precedes acquisition")
        if self.pattern == "motion-course":
            from controller_course import controller_pose_at
            return self.mapping.goal(controller_pose_at((source_ns-self.start_ns)/1e9))
        position = ((.001, 0., 0.) if self.pattern == "step" else
                    (0., 0., .002 * ((source_ns-self.start_ns)/1e9)))
        return self.mapping.goal(Pose(position, (0., 0., 0., 1.)))


class ScriptedOperator:
    def __init__(self, frequency_hz=60., send=None):
        if not 1 <= frequency_hz <= 120:
            raise ValueError("finite controller frequency required")
        self.period_ns = round(1e9 / frequency_hz)
        self.send = send
        self._transport_ready=getattr(send,"ready",getattr(getattr(send,"__self__",None),"ready",None))
        self.lock = Lock()
        self.stopped = Event()
        self.channels = {}
        self.presentation = None
        self.queues = {c: Queue(maxsize=1) for c in ("left", "right")}
        self.sequences = {c: 0 for c in self.queues}
        self.times = {c: [] for c in self.queues}
        self.suppressed_ticks = {c: [] for c in self.queues}
        self.suppressed_ticks_truncated = 0
        self.dropped = 0
        self.sent = 0
        self._counter_snapshot={"sample_ns":None,"sent":0,"send_offer_rejected":0,"timestamps_truncated":0,
            "suppressed_sampling_ticks":{"left":0,"right":0},"suppressed_ticks_truncated":0}
        self.timestamps_truncated = 0
        self.failure = None
        self.thread = Thread(target=self._run, name="scripted-controller-source", daemon=True)
        self.thread.start()

    def configure(self, channels, presentation):
        with self.lock:
            self.channels = dict(channels)
            self.presentation = presentation

    def _run(self):
        deadline = time.monotonic_ns()
        try:
            while not self.stopped.is_set():
                if self._transport_ready is not None and not self._transport_ready.is_set():
                    self.stopped.wait(.002)
                    continue
                self.stopped.wait(max(0., (deadline-time.monotonic_ns())/1e9))
                if self.stopped.is_set():
                    return
                with self.lock:
                    channels, shown = self.channels, self.presentation
                # Timestamp the acquired immutable inputs. A delayed lock may
                # expose an ACK/configuration newer than a pre-lock clock read.
                source_ns = time.monotonic_ns()
                for channel, config in channels.items():
                    if not config.enabled or shown is None:
                        continue
                    if not config.enabled_at(source_ns):
                        if len(self.suppressed_ticks[channel])<20_000:
                            self.suppressed_ticks[channel].append(source_ns)
                        else:
                            self.suppressed_ticks_truncated+=1
                        continue
                    stamp, goal = config.stamp, config.goal_at(source_ns)
                    self.sequences[channel] += 1
                    value = WireIntent(config.robot_id, stamp.session_epoch, config.participant_id, channel,
                        stamp.grab_generation, stamp.stop_generation, self.sequences[channel], source_ns,
                        "local-monotonic", stamp.config_hash, stamp.model_hash, stamp.scene_revision,
                        stamp.calibration_revision, goal.position, goal.orientation, shown.reference.epoch,
                        shown.reference.frame_id, shown.reference.profile_hash, shown.presented_ns, shown.valid_until_ns)
                    packet = encode_intent(value)
                    if len(self.times[channel]) < 20_000:
                        self.times[channel].append(source_ns)
                    else:
                        self.timestamps_truncated += 1
                    if self.send is not None:
                        offered=self.send(packet)
                        self.dropped += not offered
                        self.sent += bool(offered)
                    else:
                        queue = self.queues[channel]
                        try:
                            queue.put_nowait(packet)
                        except Full:
                            try:
                                queue.get_nowait()
                            except Empty:
                                pass
                            queue.put_nowait(packet)
                            self.dropped += 1
                self._counter_snapshot={"sample_ns":source_ns,"sent":self.sent,
                    "send_offer_rejected":self.dropped,"timestamps_truncated":self.timestamps_truncated,
                    "suppressed_sampling_ticks":{c:len(values) for c,values in self.suppressed_ticks.items()},
                    "suppressed_ticks_truncated":self.suppressed_ticks_truncated}
                deadline += self.period_ns
                if source_ns-deadline > self.period_ns:
                    deadline = source_ns+self.period_ns
        except Exception as exception:
            self.failure = type(exception).__name__+":"+str(exception)

    def poll(self):
        result = []
        for queue in self.queues.values():
            try:
                result.append(queue.get_nowait())
            except Empty:
                pass
        return result

    def counters_snapshot(self):
        return dict(self._counter_snapshot)

    def request_close(self):
        """Stop sampling without waiting for another owned source."""
        self.stopped.set()

    def close(self):
        self.request_close()
        self.thread.join(1)
        return {"alive": self.thread.is_alive(), "failure": self.failure,
                "sample_times_ns": self.times, "dropped": self.dropped,
                "counters_snapshot":self.counters_snapshot(),
                "timestamps_truncated": self.timestamps_truncated,
                "suppressed_sampling_ticks_ns":self.suppressed_ticks,
                "suppressed_ticks_truncated":self.suppressed_ticks_truncated,
                "target_hz": 1e9/self.period_ns}
