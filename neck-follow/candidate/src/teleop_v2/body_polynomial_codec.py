"""Bounded versioned coefficients for owned1/2/3/7/20-axis body handoffs.

The existing seven-axis TPP1 protocol/native decoder is unchanged. This format
is internal process data, never input authority or collision proof.
"""
import math,struct
import numpy as np
from .motion import PolynomialTrajectory,PolynomialPhase

MAGIC=b'TBP2'
AXES=(1,2,3,7,20)
HEADER=struct.Struct('!4sBd')
PHASE=struct.Struct('!5d')
MAX_BYTES=HEADER.size+20+20*32*PHASE.size
FIELDS=('duration','position','velocity','acceleration','jerk')


def _encode_fields(path):
    if (type(path) is not PolynomialTrajectory or set(vars(path))!={'duration','axes'} or
            type(path.axes) is not tuple or len(path.axes)not in AXES or
            type(path.duration)not in(int,float,np.float64) or not math.isfinite(path.duration) or
            any(type(axis) is not tuple or not 1<=len(axis)<=32 for axis in path.axes)):
        raise ValueError('bounded_body_polynomial_shape_required')
    for axis in path.axes:
        for phase in axis:
            if (type(phase) is not PolynomialPhase or set(vars(phase))!=set(FIELDS) or
                    any(type(getattr(phase,k))not in(int,float,np.float64)or not math.isfinite(getattr(phase,k))for k in FIELDS)):
                raise ValueError('canonical_body_polynomial_phase_required')
    # Snapshot only primitive fields. The caller checks duration, totals
    # and joins without executing supplied instance methods or conversions.
    return (HEADER.pack(MAGIC,len(path.axes),path.duration)+bytes(len(axis)for axis in path.axes)+
            b''.join(PHASE.pack(*(getattr(phase,k)for k in FIELDS))for axis in path.axes for phase in axis))


def encode(path):
    raw=_encode_fields(path)
    PolynomialTrajectory(float(path.duration),path.axes)
    return raw


def canonicalize(path):
    """Snapshot primitive fields, then validate the copied graph exactly once.

    No supplied instance methods execute. The returned graph is reconstructed
    from the same canonical bounded bytes used by ordinary admission.
    """
    raw=_encode_fields(path)
    return raw,decode(raw)


def decode(raw):
    if type(raw) is not bytes or not HEADER.size+1<=len(raw)<=MAX_BYTES:
        raise ValueError('bounded_body_polynomial_bytes_required')
    magic,n,duration=HEADER.unpack_from(raw)
    if magic!=MAGIC or n not in AXES or len(raw)<HEADER.size+n:
        raise ValueError('body_polynomial_version_and_axis_count_required')
    counts=raw[HEADER.size:HEADER.size+n]
    if any(not 1<=count<=32 for count in counts)or len(raw)!=HEADER.size+n+sum(counts)*PHASE.size:
        raise ValueError('exact_body_polynomial_counts_required')
    offset=HEADER.size+n;axes=[]
    for count in counts:
        phases=[]
        for _ in range(count):
            phases.append(PolynomialPhase(*PHASE.unpack_from(raw,offset)));offset+=PHASE.size
        axes.append(tuple(phases))
    return PolynomialTrajectory(duration,tuple(axes))


def exact_phase_prefix(whole,prefix):
    """Exact original coefficient prefix, without time-slicing arithmetic.

    Ordinary.then(brake).pad_to(horizon) preserves the original phase tuple
    prefix. Re-slicing near a rounded sum can invent a tiny tail of the next
    phase; it is unsuitable for checking coefficient lineage.
    """
    if (type(whole) is not PolynomialTrajectory or type(prefix) is not PolynomialTrajectory or
            len(whole.axes)!=len(prefix.axes) or not 0<=prefix.duration<=whole.duration):return False
    encode(whole);encode(prefix)  # Validate each supplied graph independently.
    # A well-formed path starting later is simply not a prefix. Constructing
    # a new trajectory with its duration and the old phase lengths would raise
    # before returning that rejection, despite both inputs being valid.
    return all(len(axis)>=len(expected)and all(
        PHASE.pack(*(getattr(actual,k)for k in FIELDS))==
        PHASE.pack(*(getattr(wanted,k)for k in FIELDS))
        for actual,wanted in zip(axis,expected))for axis,expected in zip(whole.axes,prefix.axes))


def canonical_phase_prefix(whole,prefix):
    """Exact prefix of two already canonical, locally owned graphs.

    Ordinary.then(brake).pad_to(horizon) preserves the original phase tuple
    prefix. Re-slicing near a rounded sum can invent a tiny tail of the next
    phase; it is unsuitable for checking coefficient lineage.
    """
    if (type(whole) is not PolynomialTrajectory or type(prefix) is not PolynomialTrajectory or
            len(whole.axes)!=len(prefix.axes) or not 0<=prefix.duration<=whole.duration):return False
    # A well-formed path starting later is simply not a prefix. Constructing
    # a new trajectory with its duration and the old phase lengths would raise
    # before returning that rejection, despite both inputs being valid.
    return all(len(axis)>=len(expected)and all(
        PHASE.pack(*(getattr(actual,k)for k in FIELDS))==
        PHASE.pack(*(getattr(wanted,k)for k in FIELDS))
        for actual,wanted in zip(axis,expected))for axis,expected in zip(whole.axes,prefix.axes))
