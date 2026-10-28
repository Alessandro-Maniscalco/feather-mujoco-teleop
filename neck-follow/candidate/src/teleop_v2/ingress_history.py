"""Original native pose samples for rate fitting, never a queue of goals.

The transport retains at most eight authenticated parse receipts before its
latest-value handoff replaces intermediate samples. Only the newest intent may
enter motion authority. The owner revalidates every historical input against
current identity, clock, feedback and capture geometry before fitting.
"""
from collections import deque

from .source_history import SourceHistory, POLICY as FIT_POLICY
from .transport import ParsedIntent, WireIntent, to_domain_intent

POLICY={"schema":"original-native-pose-history-v1", "maximum_samples":8,
        "maximum_span_ns":100_000_000, "authority":"newest intent only",
        "fit_gap_ns":50_000_000, "received_pose_slot_bytes":32_768}


def wire_identity(wire):
    return tuple(getattr(wire,name) for name in (
        'robot_id','participant_id','channel','session_epoch','grab_generation',
        'stop_generation','config_hash','model_hash','scene_revision','calibration_revision','clock_epoch',
        'frame_epoch','profile_hash'))


class NativePoseWindow:
    def __init__(self):
        self.rows=deque(maxlen=POLICY['maximum_samples'])

    def observe(self,parsed,authenticated_participant):
        if type(parsed) is not ParsedIntent or type(parsed.wire) is not WireIntent:
            raise ValueError('owned strict pose parse receipt required')
        wire=parsed.wire
        if wire.participant_id!=authenticated_participant:
            raise ValueError('native pose history sender mismatch')
        if self.rows:
            prior=self.rows[-1]
            if wire_identity(wire)!=wire_identity(prior.wire):self.rows.clear()
            elif wire.sequence<=prior.wire.sequence or wire.source_time_ns<=prior.wire.source_time_ns:
                if parsed.raw==prior.raw:return tuple(self.rows)
                self.rows.clear()
                return ()  # The ordinary latest admission still rejects replay.
        self.rows.append(parsed)
        while len(self.rows)>1 and wire.source_time_ns-self.rows[0].wire.source_time_ns>POLICY['maximum_span_ns']:
            self.rows.popleft()
        return tuple(self.rows)

    def observe_window(self,rows,authenticated_participant):
        from .intent_window import validate
        validate(rows)
        if any(p.wire.participant_id!=authenticated_participant for p in rows):
            raise ValueError('native pose history sender mismatch')
        latest=rows[-1].wire
        prior=tuple(self.rows)
        if prior and wire_identity(prior[-1].wire)==wire_identity(latest):
            if latest.sequence<=prior[-1].wire.sequence or latest.source_time_ns<=prior[-1].wire.source_time_ns:
                raise ValueError('original_window_replay')
            retained={p.wire.sequence:p for p in prior}
            for p in rows:
                old=retained.get(p.wire.sequence)
                if old is not None and old.raw!=p.raw:raise ValueError('original_window_duplicate_mutation')
                retained[p.wire.sequence]=p
            combined=tuple(sorted(retained.values(),key=lambda p:p.wire.sequence))
        else:combined=rows
        if any(a.wire.source_time_ns>=b.wire.source_time_ns for a,b in zip(combined,combined[1:])):
            raise ValueError('original_window_merged_time_order')
        result=NativePoseWindow()
        for p in combined:
            result.observe(p,authenticated_participant)
        if not result.rows or result.rows[-1].raw!=rows[-1].raw:
            raise ValueError('original_window_newest_binding')
        self.rows=result.rows
        return tuple(self.rows)


def qualified_history(event,newest,proof,now_ns,supervisor,*,clock_rate_bound_ppm=None):
    """Build a numerical history without mutating supervisor or granting work.

    None means invalid/missing history. The caller retains the unchanged newest
    goal and uses the existing zero-feedforward warmup, never guessed samples.
    """
    rows=event.get('original_pose_history')
    if (event.get('pose_history_policy')!=POLICY or type(rows) is not tuple
            or not 1<=len(rows)<=POLICY['maximum_samples']
            or type(rows[-1]) is not ParsedIntent or rows[-1].raw!=event.get('data')):
        return None
    if supervisor.channels[newest.channel].latest is not newest:
        return None  # Only the already admitted newest intent supplies context.
    if clock_rate_bound_ppm is not None and proof.drift_ppm>clock_rate_bound_ppm:return None
    result=SourceHistory() if clock_rate_bound_ppm is None else SourceHistory(clock_rate_bound_ppm=clock_rate_bound_ppm)
    last=None
    channel=supervisor.channels[newest.channel]
    cutoff=getattr(channel,'history_reset_ns',channel.brake_started_ns)
    try:
        if (type(rows[0]) is not ParsedIntent or
                rows[-1].wire.source_time_ns-rows[0].wire.source_time_ns>POLICY['maximum_span_ns']):return None
        for parsed in rows:
            if type(parsed) is not ParsedIntent or type(parsed.wire) is not WireIntent:return None
            wire=parsed.wire
            if last is not None and (wire_identity(wire)!=wire_identity(last)
                    or wire.sequence<=last.sequence or wire.source_time_ns<=last.source_time_ns):return None
            last=wire
            intent=to_domain_intent(wire,proof,now_ns,expected_robot_id=supervisor.robot_id,
                                   authenticated_participant=event['participant_id'])
            if intent.stamp!=newest.stamp or intent.channel!=newest.channel or supervisor._intent_reason(intent,now_ns):
                return None
            if parsed is rows[-1] and intent!=newest:return None
            # Permission changes and unannounced brakes reset the trend. A
            # precisely forecast reference brake does not change pose identity
            # or permission. History remains numerical; only newest is admitted.
            if intent.source.earliest_ns<=cutoff and parsed is not rows[-1]:continue
            result.observe(intent,now_ns)
        if not result.snapshot() or result.snapshot()[-1][0]!=newest:return None
        return result
    except (ValueError,TypeError,KeyError,AttributeError):
        return None


assert (POLICY['maximum_samples'],POLICY['maximum_span_ns'],POLICY['fit_gap_ns']) == (
    FIT_POLICY['maximum_samples'],FIT_POLICY['maximum_span_ns'],FIT_POLICY['maximum_adjacent_gap_ns'])
