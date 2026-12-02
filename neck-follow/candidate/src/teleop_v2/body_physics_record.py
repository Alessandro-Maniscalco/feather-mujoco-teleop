"""Complete20+3 fixed-layout originals, separate from the old14+neck format."""
import numpy as np

SCHEMA='complete-body-physics-fixed-layout-v1'
WAN_SCHEMA='complete-body-physics-fixed-layout-wan-v1'
GRIPPER_SCHEMA='complete-body-and-4310-physics-fixed-layout-v1'
GRIPPER_WAN_SCHEMA='complete-body-and-4310-physics-fixed-layout-wan-v1'
BODY_DIMENSIONS=(30,29,23)
GRIPPER_DIMENSIONS=(34,33,27)
GROUPS=('left','right','head','torso','steering','wheels')
MODES=('hold','pursuit','braking')
PHASES=('disabled','enabled','parking','parked_disabled','supported_hold')
AUTHORITY=('mode','deadline_ns','original_ns','earliest_ns','latest_ns','proof_expires_ns','budget_ns','reference_revision','clock_bytes')
TIMES=('original_ns','simulation_time_ns','physics_revision','owner_cycle_index')
FLAGS=('acquired_support_enabled','owner_support_enabled','operator_enabled','stop_latched','healthy','focused','clock_valid','connected')
OPERATION=('generation','phase','admitted_ns','deadline_ns','recognized_ns','edge_generation','edge_original_ns','source_original_ns')


def dtype_for(nq,nv,nu):
    if (type(nq),type(nv),type(nu))!=(int,int,int)or(nq,nv,nu) not in (BODY_DIMENSIONS,GRIPPER_DIMENSIONS):
        raise ValueError('exact_complete_body_record_model_dimensions_required')
    return np.dtype([('times','<i8',(4,)),('simulation_time_s','<f8'),('flags','<i8',(8,)),('authority','<i8',(6,9)),
        ('clock','S256',(6,)),('operation','<i8',(8,)),('operation_hash','S64'),('last_commit','S64'),
        ('session','S256'),('context','<i8',(5,)),('body_measured','<f8',(4,20)),('wheel_measured','<f8',(4,3)),
        ('body_reference','<f8',(3,20)),('wheel_reference','<f8',(3,3)),('actuator_force','<f8',(nu,)),
        ('qpos','<f8',(nq,)),('qvel','<f8',(nv,)),('qacc','<f8',(nv,)),
        ('wrists_world','<f8',(2,12)),('base_world','<f8',(12,))],align=False)


def decode(raw,*,schema=SCHEMA,latency_profile_name=None):
    local=schema in (SCHEMA,GRIPPER_SCHEMA)
    grippers=schema in (GRIPPER_SCHEMA,GRIPPER_WAN_SCHEMA)
    if not local and schema not in (WAN_SCHEMA,GRIPPER_WAN_SCHEMA):
        raise ValueError('explicit_known_body_record_schema_required')
    # Old callers retain local and WAN-v1 interpretation. WAN-v2 must be
    # explicitly selected after its original metadata has been verified.
    name=('local-v1' if local else 'wan-mujoco-v1') if latency_profile_name is None else latency_profile_name
    from .latency_profile import latency_profile
    profile=latency_profile(name)
    if local!=(profile.name=='local-v1'):raise ValueError('body_record_profile_schema_mismatch')
    limit=profile.input_ns
    if type(raw)is not bytes:raise ValueError('immutable_body_record_bytes_required')
    dtype=dtype_for(*(GRIPPER_DIMENSIONS if grippers else BODY_DIMENSIONS))
    if len(raw)!=dtype.itemsize:raise ValueError('exact_complete_body_record_size_required')
    row=np.frombuffer(raw,dtype=dtype,count=1)[0];authority=[]
    if (np.any(row['times']<0)or np.any((row['flags']!=0)&(row['flags']!=1))or
            row['operation'][0]<0 or not 0<=row['operation'][1]<len(PHASES)):
        raise ValueError('body_record_header')
    for group,state,clock in zip(GROUPS,row['authority'],row['clock']):
        mode,deadline,original,early,late,expiry,budget,revision,size=map(int,state)
        if (mode not in range(3)or deadline<0 or revision<0 or not 0<=size<=256 or
                budget< -1 or budget>limit or mode!=1 and budget!=-1 or mode==1 and budget<0):
            raise ValueError('body_record_authority')
        encoded=bytes(clock)
        if len(encoded)!=size:raise ValueError('body_record_exact_clock_length')
        try:epoch=encoded.decode('utf8')
        except UnicodeDecodeError as error:raise ValueError('body_record_clock_encoding')from error
        source=None
        if original<0:
            if (original,early,late,expiry)!=(-1,-1,-1,-1)or size:
                raise ValueError('body_record_absent_source')
            if mode==1 and (group not in ('left','right','head','torso')or
                    PHASES[int(row['operation'][1])]!='parking'or len(bytes(row['operation_hash']))!=64 or
                    deadline!=int(row['operation'][3])):raise ValueError('body_record_local_park_binding')
        else:
            if not epoch or not 0<=early<=late or expiry<0:raise ValueError('body_record_source')
            source=dict(clock_epoch=epoch,original_ns=original,earliest_ns=early,latest_ns=late,proof_expires_ns=expiry)
        authority.append(dict(group=group,mode=MODES[mode],deadline_ns=deadline,source=source,
            budget_ns=None if budget<0 else budget,reference_revision=revision))
    return dict(original_ns=int(row['times'][0]),simulation_time_ns=int(row['times'][1]),simulation_time_s=float(row['simulation_time_s']),
        physics_revision=int(row['times'][2]),owner_cycle_index=int(row['times'][3]),
        flags={name:bool(value)for name,value in zip(FLAGS,row['flags'])},authority=authority,
        operation={name:PHASES[int(value)]if name=='phase'else int(value)for name,value in zip(OPERATION,row['operation'])},
        operation_hash=bytes(row['operation_hash']).decode('ascii'),last_commit=bytes(row['last_commit']).decode('ascii'),
        session=bytes(row['session']).decode('utf8'),context=tuple(int(x)for x in row['context']),
        body_measured=row['body_measured'],wheel_measured=row['wheel_measured'],
        body_reference=row['body_reference'],wheel_reference=row['wheel_reference'],actuator_force=row['actuator_force'],
        qpos=row['qpos'],qvel=row['qvel'],qacc=row['qacc'],wrists_world=row['wrists_world'],base_world=row['base_world'])
