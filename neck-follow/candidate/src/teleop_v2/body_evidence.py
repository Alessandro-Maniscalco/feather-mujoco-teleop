"""Owned complete-body evidence normalization; no motion or process authority."""
from dataclasses import fields,is_dataclass
import math
import numpy as np
def _body_event_value(value,depth=0,budget=None):
    """Bounded owned evidence conversion, retaining exact clock integers."""
    budget=[4096]if budget is None else budget;budget[0]-=1
    if budget[0]<0 or depth>32:raise ValueError('bounded_complete_body_event_required')
    # Scalars need no dataclass/array/container conversion. Sanitization remains
    # independent below, including secret/key/string and JSON bounds.
    if type(value)in(str,int,bool,type(None)):return value
    if type(value)is float:
        return value if math.isfinite(value)else {'__teleop_evidence_float__':repr(value)}
    def convert(x):return _body_event_value(x,depth+1,budget)
    if is_dataclass(value)and not isinstance(value,type):
        if not type(value).__module__.startswith('teleop_v2.'):
            raise ValueError('owned_complete_body_dataclass_required')
        return {f.name:convert(getattr(value,f.name))for f in fields(value)}
    if isinstance(value,np.ndarray):
        if value.size>4096 or value.dtype.kind not in 'biuf':
            raise ValueError('bounded_numeric_body_event_array_required')
        if type(value)is np.ndarray and value.ndim==1 and value.dtype.itemsize<=8 and np.isfinite(value).all():
            # Exactly the old array -> list -> scalar node/depth accounting,
            # with one numeric tolist conversion instead of per-item dispatch.
            budget[0]-=1+int(value.size)
            if budget[0]<0 or depth+1>32 or(value.size and depth+2>32):
                raise ValueError('bounded_complete_body_event_required')
            return value.tolist()
        return convert(value.tolist())
    if isinstance(value,np.generic):return convert(value.item())
    if isinstance(value,dict):
        if len(value)>4096:raise ValueError('bounded_complete_body_event_required')
        return {k:convert(v)for k,v in value.items()}
    if isinstance(value,(list,tuple)):
        if len(value)>4096:raise ValueError('bounded_complete_body_event_required')
        return [convert(x)for x in value]
    if isinstance(value,float)and not math.isfinite(value):
        return {'__teleop_evidence_float__':repr(value)}
    # Existing sanitizer validates scalar/key/string bounds and redacts keys.
    return value

def _clean_body_interval(event):
    """The ORIGINAL two-stage normalization, isolated from the motion owner."""
    from teleop_v2.diagnostics import sanitized
    return sanitized(_body_event_value(event))


INTERVAL_ORDER=(
    'kind','interval_id','checked_before_actuation','snapshot_capture_phase','upcoming_physics_revision',
    'measurement_revision','measurement_ns','checked_ns','boundary_ns','operation_phase','operation',
    'executing_brakes','sources','frames','source_deadlines','reference_step','region_identity',
    'current_body','next_body','current_wheels','next_wheels','accepted','reason','brake_valid',
    'cell_id','minimum_margin_m','scope','ordinary_groups','actuation_checked_ns','actuation_fenced_ns',
    'recorded_after_physics_revision','recorded_after_measurement_ns')
INTERVAL_FIELDS=frozenset(INTERVAL_ORDER)
def owned_interval_bytes(event,maximum):
    """Bound the fixed owned envelope, then freeze ALL values into pickle bytes."""
    import pickle
    from .motion import JointState
    from .domain import SourceTime,PresentedFrame,FrameReference
    from .body_operations import ParkOperation
    from .y_gesture import EnableDisableRequest
    if type(event)is not dict or set(event)!=INTERVAL_FIELDS or event['kind']!='guarded_motion_interval':
        raise ValueError('exact_owned_interval_schema')
    states={'current_body':20,'next_body':20,'current_wheels':3,'next_wheels':3}
    for key,n in states.items():
        state=event[key]
        if type(state)is not JointState or any(type(a)is not np.ndarray or a.dtype!=np.float64 or
                a.shape!=(n,)or not a.flags.c_contiguous or a.flags.writeable for a in(state.position,state.velocity,state.acceleration)):
            raise ValueError('immutable_owned_interval_vectors')
    allowed=(SourceTime,PresentedFrame,FrameReference,ParkOperation,EnableDisableRequest)
    nodes=[512]
    def metadata(value,depth=0):
        nodes[0]-=1
        if nodes[0]<0 or depth>10:raise ValueError('bounded_owned_interval_metadata')
        if type(value)in(int,float,bool,type(None)):return
        if type(value)is str:
            if len(value)>4096:raise ValueError('bounded_owned_interval_string')
            return
        if type(value)in allowed:items=[getattr(value,f.name)for f in fields(value)]
        elif type(value)is dict:
            if len(value)>32 or any(type(k)is not str or len(k)>256 for k in value):raise ValueError('bounded_owned_interval_dictionary')
            items=value.values()
        elif type(value)in(tuple,list):
            if len(value)>32:raise ValueError('bounded_owned_interval_sequence')
            items=value
        else:raise ValueError('typed_owned_interval_metadata')
        for item in items:metadata(item,depth+1)
    for key,value in event.items():
        if key not in states:metadata(value)
    metadata={k:v for k,v in event.items()if k not in states}
    vectors=tuple(tuple(getattr(event[k],name).tobytes()for name in('position','velocity','acceleration'))for k in states)
    raw=pickle.dumps(('owned-body-interval-v1',tuple(event),metadata,vectors),protocol=5)
    if not 0<len(raw)<=maximum:raise ValueError('bounded_owned_interval_payload')
    return raw

def decode_owned_interval(raw,maximum):
    """Private producer bytes only; restore exact arrays before normalization."""
    import pickle
    from .motion import JointState
    if type(raw)is not bytes or not 0<len(raw)<=maximum:raise ValueError('bounded_owned_interval_payload')
    value=pickle.loads(raw)
    if type(value)is not tuple or len(value)!=4 or value[0]!='owned-body-interval-v1':
        raise ValueError('owned_interval_envelope_version')
    _,order,metadata,vectors=value
    states={'current_body':20,'next_body':20,'current_wheels':3,'next_wheels':3}
    if type(order)is not tuple or len(order)!=len(INTERVAL_FIELDS)or set(order)!=INTERVAL_FIELDS or type(metadata)is not dict or set(metadata)!=INTERVAL_FIELDS-set(states)or type(vectors)is not tuple or len(vectors)!=4:
        raise ValueError('exact_owned_interval_envelope')
    event=metadata.copy()
    for (key,n),parts in zip(states.items(),vectors):
        if type(parts)is not tuple or len(parts)!=3 or any(type(x)is not bytes or len(x)!=8*n for x in parts):
            raise ValueError('exact_owned_interval_vector_bytes')
        event[key]=JointState(*(np.frombuffer(x,dtype=np.float64)for x in parts))
    # Preserve original field insertion order, hence exact legacy pickle bytes.
    return {key:event[key]for key in order}
