"""Read-only operator diagnostics, never routed to the motion gateway."""
import json
import math
import time
import zlib

from feather_teleop_ajux.timing import TimingTrace

POSES = ('left','right','head','left_target','right_target','left_actual','right_actual','left_cube','right_cube')
POSE_NUMBERS = ('x','y','z','qx','qy','qz','qw')
STRINGS = ('build','source_kind','client_epoch','robot_reason','connection_reason','motion_mode','planner_reason','bounds_backend')
BOOLS = ('connected','focused','paused','curved','clock_ready','collision_blocked','head_blocked','ik_converged',
         'planner_known','planner_accepted','planner_compute_limited','trace_faulted')
NUMBERS = ('schema_version','diagnostic_id','control_sequence','state_sequence','frame_id','client_time_s','target_sample_time_s',
           'capture_time_s','observation_time_s','clock_lower_s','clock_upper_s','camera_age_ms','state_age_ms','video_gap_ms',
           'state_gap_ms','pair_gap_ms','rtt_ms','recovery_seconds','left_recovery_s','right_recovery_s','readiness','failure_mask',
           'left_grip_flags','right_grip_flags','left_tracking_state','right_tracking_state','head_tracking_state','trace_dropped',
           'gain','feedback_speed','camera_x','camera_y','base_x','base_y','left_error_m','right_error_m','left_error_deg','right_error_deg',
           'planner_compute_ms','torso_input','torso_actual_m','torso_target_m','left_closure_input','right_closure_input','left_closure_actual','right_closure_actual',
           'unity_frame_count','app_frame_ms','video_width','video_height')

def finite(value):
    return type(value) in (int,float) and math.isfinite(value) and abs(value)<1e15

class OperatorDiagnostics:
    def __init__(self, trace=None):
        self.trace = trace or TimingTrace('operator_diagnostics',max_bytes=8*1024*1024,max_files=32)
        self.sid, self.last_time = None, float('-inf')
        self.parts, self.assembly_sid = {}, None

    def assemble(self, raw, sid, now):
        if not raw.startswith(b'FQD2'): return raw
        if len(raw)<=14 or len(raw)>1300: return None
        identity=int.from_bytes(raw[4:12],'little');index,count=raw[12:14]
        if count<2 or count>7 or index>=count: return None
        if self.assembly_sid!=sid: self.parts.clear();self.assembly_sid=sid
        self.parts={key:value for key,value in self.parts.items() if now-value[0]<.6}
        if identity not in self.parts:
            if len(self.parts)>=8:return None
            self.parts[identity]=(now,count,{})
        started,total,pieces=self.parts[identity]
        if count!=total or (index in pieces and pieces[index]!=raw[14:]):
            del self.parts[identity];return None
        pieces[index]=raw[14:]
        if sum(map(len,pieces.values()))>8192:del self.parts[identity];return None
        if len(pieces)!=total:return None
        del self.parts[identity]
        return b''.join(pieces[i] for i in range(total))

    def accept(self, packet, operator_sid):
        participant = getattr(packet,'participant',None)
        if packet.topic!='operator.diagnostics' or operator_sid is None or getattr(participant,'identity',None)!='operator' or getattr(participant,'sid',None)!=operator_sid:
            return False
        if len(packet.data)>8192: return False
        try:
            now=time.monotonic();raw=self.assemble(packet.data,operator_sid,now)
            if raw is None:return False
            if raw.startswith(b'FQD1'):
                decoder=zlib.decompressobj(16+zlib.MAX_WBITS)
                raw=decoder.decompress(raw[4:],8193)
                if len(raw)>8192 or not decoder.eof or decoder.unused_data: return False
            data=json.loads(raw)
            if not isinstance(data,dict) or type(data.get('schema_version')) is not int or data['schema_version'] not in (1,2): return False
            required=('diagnostic_id','client_time_s','control_sequence','frame_id','failure_mask','left_grip_flags','right_grip_flags','recovery_seconds')
            if any(key not in data for key in required): return False
            clean={}
            for key in STRINGS:
                if key in data:
                    if not isinstance(data[key],str) or len(data[key])>256: return False
                    clean[key]=data[key]
            if not clean.get('client_epoch'): return False
            for key in NUMBERS:
                if key in data:
                    if not finite(data[key]): return False
                    clean[key]=data[key]
            for key in BOOLS:
                if key in data:
                    if type(data[key]) is not bool: return False
                    clean[key]=data[key]
            for key in POSES:
                if key not in data: continue
                pose=data[key]
                if not isinstance(pose,dict): return False
                if any(not finite(pose.get(k)) for k in POSE_NUMBERS): return False
                if any(type(pose.get(k)) is not bool for k in ('valid','tracked','clutch')): return False
                clean[key]={k:pose[k] for k in (*POSE_NUMBERS,'valid','tracked','clutch')}
        except (ValueError,TypeError,UnicodeDecodeError,RecursionError,OverflowError,zlib.error): return False
        if self.sid!=operator_sid: self.sid,self.last_time=operator_sid,float('-inf')
        if now-self.last_time<.09: return False
        self.last_time=now
        self.trace.record('operator_snapshot',clean['diagnostic_id'],snapshot=clean)
        return True

    def close(self): self.trace.close()
