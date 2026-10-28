"""Bounded packed derivative history for the explicit resolved-rate candidate.

This internal process payload is data, never motion authority. Fixed-width
records retain original source/admission clocks and exact newest identity/frame
binding. The worker revalidates every record before fitting. Old full-Intent
archive interpretation remains in source_history, not this production decoder.
"""
import math
import struct

from .domain import Intent,SourceTime,GenerationStamp,PresentedFrame,FrameReference
from .mapping import Pose

MAGIC=b"THS2"
RELATIVE_MAGIC=b'THS3'
RECORD=struct.Struct("!6qB7d")
MAX_SAMPLES=8
CODEC_POLICY={"schema":"THS2", "maximum_samples":MAX_SAMPLES,
    "record_bytes":RECORD.size, "byte_order":"network", "record":"six signed 64-bit original clock/sequence/admission integers, one presence flag, seven binary64 pose values",
    "newest_binding":"exact shared identity, source, pose, sequence and PresentedFrame",
    "invalid_history":"zero feedforward without changing newest goal or expiry"}

def codec_policy(clock_rate_bound_ppm=None):
    if clock_rate_bound_ppm is None:return dict(CODEC_POLICY)
    from .source_history import check_clock_rate_bound
    check_clock_rate_bound(clock_rate_bound_ppm)
    return {**CODEC_POLICY,'schema':'THS3','clock_rate_bound_ppm':clock_rate_bound_ppm,
        'fit_clock':'Original timestamps from one authenticated epoch; integer deltas before float conversion'}

def identity_key(intent):
    stamp=intent.stamp
    return (intent.channel,intent.participant_id,intent.robot_id,intent.source.clock_epoch,
            (stamp.session_epoch,stamp.grab_generation,stamp.stop_generation,stamp.config_hash,
             stamp.model_hash,stamp.scene_revision,stamp.calibration_revision))

def valid_identity(key):
    if type(key) is not tuple or len(key)!=5 or type(key[4]) is not tuple or len(key[4])!=7:
        return False
    stamp=key[4]
    if any(type(value) is not str or not 0<len(value.encode("utf-8"))<=256 for value in (*key[:4],stamp[0],stamp[3],stamp[4])):
        return False
    return all(type(value) is int and 0<=value<1<<63 for value in (stamp[1],stamp[2],stamp[5],stamp[6]))

def valid_frame_key(key):
    return (type(key) is tuple and len(key)==5
            and all(type(v) is str and 0<len(v.encode("utf-8"))<=256 for v in (key[0],key[2]))
            and all(type(v) is int and 0<=v<1<<63 for v in (key[1],key[3],key[4]))
            and key[4]>=key[3])

def frame_key(intent):
    frame=intent.presented_frame
    if type(frame) is not PresentedFrame or type(frame.reference) is not FrameReference:
        raise ValueError("invalid_latest_frame_type")
    ref=frame.reference
    key=(ref.epoch,ref.frame_id,ref.profile_hash,frame.presented_ns,frame.valid_until_ns)
    if (any(type(v) is not str or not 0<len(v.encode("utf-8"))<=256 for v in (key[0],key[2]))
            or any(type(v) is not int or not 0<=v<1<<63 for v in (key[1],key[3],key[4]))
            or key[4]<key[3]):
        raise ValueError("invalid_latest_frame")
    return key

def bound_identity(key,newest):
    return (type(key) is tuple and len(key)==2 and valid_identity(key[0])
            and key[0]==identity_key(newest) and valid_frame_key(key[1]) and key[1]==frame_key(newest))

def encode_history(snapshot,*,clock_rate_bound_ppm=None):
    relative=clock_rate_bound_ppm is not None
    if relative:
        from .source_history import check_clock_rate_bound
        check_clock_rate_bound(clock_rate_bound_ppm)
    if type(snapshot) is not tuple or len(snapshot)>MAX_SAMPLES:
        raise ValueError("invalid_history_snapshot")
    if not snapshot:
        return (RELATIVE_MAGIC,None,b'',clock_rate_bound_ppm) if relative else (MAGIC,None,b'')
    key=None;records=[]
    for item in snapshot:
        if type(item) is not tuple or len(item)!=2:
            raise ValueError("invalid_history_entry")
        intent,admitted=item
        if (type(intent) is not Intent or type(intent.source) is not SourceTime
                or type(intent.goal) is not Pose or type(intent.stamp) is not GenerationStamp):
            raise ValueError("invalid_history_value_type")
        current=identity_key(intent)
        if not valid_identity(current) or (key is not None and current!=key):
            raise ValueError("invalid_history_identity")
        key=current;source=intent.source;original=source.original_ns
        if relative and original is None:raise ValueError('original_rate_clock_required')
        integers=(intent.sequence,source.earliest_ns,source.latest_ns,source.proof_expires_ns,
                  0 if original is None else original,admitted)
        if any(type(value) is not int or not 0<=value<1<<63 for value in integers):
            raise ValueError("invalid_history_integer")
        numbers=intent.goal.position+intent.goal.orientation
        if len(numbers)!=7 or any(type(value) is not float or not math.isfinite(value) for value in numbers):
            raise ValueError("invalid_history_pose")
        records.append(RECORD.pack(*integers,int(original is not None),*numbers))
    result=(RELATIVE_MAGIC if relative else MAGIC,(key,frame_key(snapshot[-1][0])),b''.join(records))
    return (*result,clock_rate_bound_ppm) if relative else result

def valid_newest_shape(intent):
    if (type(intent) is not Intent or type(intent.source) is not SourceTime
            or type(intent.stamp) is not GenerationStamp or type(intent.goal) is not Pose):
        return False
    source=intent.source
    values=(intent.sequence,source.earliest_ns,source.latest_ns,source.proof_expires_ns)
    if source.original_ns is not None:values=(*values,source.original_ns)
    return (all(type(v) is int and 0<=v<1<<63 for v in values)
            and source.earliest_ns<=source.latest_ns and valid_identity(identity_key(intent))
            and type(intent.goal.position) is tuple and len(intent.goal.position)==3
            and type(intent.goal.orientation) is tuple and len(intent.goal.orientation)==4
            and all(type(v) is float and math.isfinite(v) for v in intent.goal.position+intent.goal.orientation))


def estimate_packed(envelope,newest,now_ns,*,clock_rate_bound_ppm=None,linear_cap_m_s=.020,angular_cap_rad_s=.1):
    """Direct numeric validation/fitting, independent of owner flags.

    Check every source/admission and exact newest binding before any fitting.
    No reconstructed Intent or permission object is manufactured.
    """
    from teleop_v2.source_history import POLICY,RateEstimate,expiry,check_clock_rate_bound,relative_duration_upper_ns
    relative=clock_rate_bound_ppm is not None
    try:
        if (not valid_newest_shape(newest) or type(now_ns) is not int or not 0<=now_ns<1<<63
                or not newest.source.latest_ns<=now_ns<expiry(newest)):
            return RateEstimate(False,'newest_not_fresh')
    except (ValueError,TypeError,AttributeError,OverflowError):
        return RateEstimate(False,'newest_not_fresh')
    zero=RateEstimate(False,'invalid_snapshot',expiry_ns=expiry(newest))
    try:
        if relative:check_clock_rate_bound(clock_rate_bound_ppm)
        if (type(envelope) is not tuple or len(envelope)!=(4 if relative else 3) or type(envelope[0]) is not bytes
                or envelope[0]!=(RELATIVE_MAGIC if relative else MAGIC) or type(envelope[2]) is not bytes
                or not bound_identity(envelope[1],newest) or relative and
                (type(envelope[3]) is not int or envelope[3]!=clock_rate_bound_ppm)):
            return zero
        raw=envelope[2]
        if not 1<=len(raw)//RECORD.size<=MAX_SAMPLES or len(raw)%RECORD.size:return zero
        rows=tuple(RECORD.iter_unpack(raw));previous=None
        for row in rows:
            seq,early,late,proof,original,admitted,present,*pose=row
            if (any(v<0 for v in row[:6]) or present not in (0,1) or (not present and original!=0)
                    or early>late or not late<=admitted<min(early+POLICY['source_lifetime_ns'],proof)
                    or admitted>now_ns or (not relative and late-early>POLICY['maximum_interval_width_ns'])
                    or (relative and present!=1)
                    or any(not math.isfinite(v) for v in pose)):
                return zero
            norm=math.sqrt(sum(v*v for v in pose[3:]))
            if abs(norm-1.)>1e-6:return zero
            if previous is not None:
                pseq,pearly,plate,_,poriginal,padmitted,ppresent,*_=previous
                if (admitted<padmitted or seq<=pseq or (original if present else early)<=(poriginal if ppresent else pearly)
                        or (not relative and early<=plate)
                        or (relative_duration_upper_ns(original-poriginal,clock_rate_bound_ppm) if relative else late-pearly)>POLICY['maximum_adjacent_gap_ns']):return zero
            previous=row
        if (relative_duration_upper_ns(rows[-1][4]-rows[0][4],clock_rate_bound_ppm) if relative else rows[-1][2]-rows[0][1])>POLICY['maximum_span_ns']:return zero
        source=newest.source
        expected=(newest.sequence,source.earliest_ns,source.latest_ns,source.proof_expires_ns,
                  0 if source.original_ns is None else source.original_ns,int(source.original_ns is not None),*newest.goal.position,*newest.goal.orientation)
        last=rows[-1]
        if (*last[:5],*last[6:])!=expected:return zero
    except (ValueError,TypeError,AttributeError,OverflowError):
        return zero
    if len(rows)==1:return RateEstimate(True,'warmup',expiry_ns=expiry(newest),samples=1)
    import numpy as np
    import pinocchio as pin
    from teleop_v2.mapping import quaternion_matrix
    if relative:times=np.asarray([(row[4]-newest.source.original_ns)/1e9 for row in rows])
    else:
        last_midpoint_twice=newest.source.earliest_ns+newest.source.latest_ns
        times=np.asarray([((row[1]+row[2])-last_midpoint_twice)/2e9 for row in rows])
    times-=times.mean();denominator=float(times@times)
    if not math.isfinite(denominator) or denominator<=0:return zero
    positions=np.asarray([row[7:10] for row in rows])-newest.goal.position
    last_rotation=quaternion_matrix(newest.goal.orientation)
    rotations=np.asarray([pin.log3(quaternion_matrix(row[10:14])@last_rotation.T) for row in rows])
    linear,angular=times@positions/denominator,times@rotations/denominator
    saturated=False
    if any(type(x)not in(int,float)or not math.isfinite(x)or x<=0 for x in (linear_cap_m_s,angular_cap_rad_s)):raise ValueError('finite_task_rate_caps_required')
    for value,cap in ((linear,linear_cap_m_s),(angular,angular_cap_rad_s)):
        norm=math.hypot(*value)
        if not math.isfinite(norm):return zero
        if norm>cap:value*=cap/norm;saturated=True
    return RateEstimate(True,'regression',tuple(map(float,linear)),tuple(map(float,angular)),expiry(newest),len(rows),saturated)
