"""One nonblocking complete-body sample sink; no actuator/authority wrapper."""
from dataclasses import asdict
import hashlib,json
import numpy as np
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_physics_record import (SCHEMA,GROUPS,MODES,PHASES,AUTHORITY,TIMES,FLAGS,OPERATION,dtype_for)


class StreamBodySubsteps:
    def __init__(self,runtime,recorder):
        if not isinstance(runtime,BodyRuntime) or runtime.substep_sink is not None:
            raise ValueError('one_complete_body_originals_sink_required')
        self.runtime,self.recorder=runtime,recorder
        model=runtime.model.mj;dtype=dtype_for(model.nq,model.nv,model.nu)
        self.row=np.zeros(1,dtype=dtype);self.sample=self.row[0]
        self.sample['authority'][:,2:7]=-1;self.sample['operation'][2:]=-1
        self.sources=[None]*6;self.operation=None;self.count=self.drops=0
        metadata=dict(encoding=SCHEMA,nq=model.nq,nv=model.nv,nu=model.nu,record_bytes=dtype.itemsize,
            times=TIMES,flags=FLAGS,authority=AUTHORITY,operation=OPERATION,modes=MODES,phases=PHASES,groups=GROUPS,
            position_axes=runtime.body_profile.names,wheel_axes=runtime.dynamics.wheels.names,
            model=runtime.model.identity,configuration=runtime.configuration.identity,physics_period_ns=2_000_000,
            simulation_time='Original float64 MuJoCo time is retained; integer simulation_time_ns is its rounded plotting representation.',
            reference_timing=runtime.plant.timing_policy,guard=runtime.guard.backend_diagnostics,
            phase_timing='Acquired support is from the passed original sample; owner support/phase are after operation update.',
            operation_hash='SHA256 of JSON asdict(ParkOperation), sorted keys, compact separators, ensure_ascii=True; original event holds the full value.',
            certificate_link='startup, admitted Enable certificate_identity, or last body_commit identity in the original runtime-events stream')
        if runtime.configuration.motion_policy=='guarded_targets_v1':
            metadata.update(motion_policy=runtime.configuration.motion_policy,region_identity=runtime.motion_guard.identity,
                region_artifact_sha256=runtime.guard_artifact_sha256,
                certificate_link='guarded_motion_startup region identity and body_target_commit; no per-command path certificate',
                pursuit_budget='Remaining original source lifetime, clipped to200ms; local park retains original20s operation deadline')
        self.stream=recorder.stream('complete-body-physics-substeps',metadata)
        runtime.substep_sink=self.record

    @staticmethod
    def _text(value,maximum):
        if type(value)is not str:raise ValueError('body_record_owned_string_required')
        encoded=value.encode('utf8')
        if len(encoded)>maximum or b'\0'in encoded:raise ValueError('bounded_body_record_string_required')
        return encoded

    def record(self,o,body,wheels,runtime):
        if runtime is not self.runtime:raise ValueError('exact_body_recorder_owner_required')
        r=self.sample;raw=o.original;s=runtime.supervisor;op=runtime.operations.operation
        r['times']=(raw.sample_ns,round(raw.simulation_time_s*1e9),raw.revision,runtime.tick_index)
        r['simulation_time_s']=raw.simulation_time_s
        r['flags']=(o.support_enabled,runtime.plant.support_enabled,s.operator_enabled,s.stop_latched,s.healthy,s.focused,s.clock_valid,s.connected)
        r['session']=self._text(s.session_epoch,256)
        r['context']=(s.stop_generation,s.scene_revision,s.calibration_revision,s.channels['left'].generation,s.channels['right'].generation)
        r['last_commit']=self._text(runtime.last_commit_identity,64)
        r['operation'][:2]=(runtime.operations.generation,PHASES.index(runtime.operations.phase))
        if op is not self.operation:
            self.operation=op
            if op is None:r['operation'][2:]=-1;r['operation_hash']=b''
            else:
                request=op.request
                r['operation'][2:]=(op.admitted_ns,op.deadline_ns,request.recognized_ns,
                    request.edge_generation,request.edge_original_ns,request.source_original_ns)
                r['operation_hash']=hashlib.sha256(json.dumps(asdict(op),sort_keys=True,separators=(',',':')).encode()).hexdigest().encode()
        for i,name in enumerate(GROUPS):
            ref=runtime.wheels.reference if name=='wheels'else runtime.body._refs[name]
            source=runtime.committed_sources['steering'if name=='wheels'else name]
            row=r['authority'][i]
            if self.sources[i]is not source:
                self.sources[i]=source
                if source is None:row[2:6]=-1;r['clock'][i]=b'';row[8]=0
                else:
                    row[2:6]=(source.original,source.earliest_ns,source.latest_ns,source.proof_expires_ns)
                    encoded=self._text(source.clock_epoch,256);r['clock'][i]=encoded;row[8]=len(encoded)
            row[0]=MODES.index(ref.mode);row[1]=ref.deadline_ns
            row[6]=-1 if ref.pursuit_budget_ns is None else ref.pursuit_budget_ns
            row[7]=runtime.wheels.revision if name=='wheels'else runtime.body._revisions[name]
        r['body_measured'][0]=o.body.position;r['body_measured'][1]=o.body.velocity
        r['body_measured'][2]=o.body.acceleration;r['body_measured'][3]=o.body_effort
        r['wheel_measured'][0]=o.wheels.position;r['wheel_measured'][1]=o.wheels.velocity
        r['wheel_measured'][2]=o.wheels.acceleration;r['wheel_measured'][3]=o.wheel_effort
        for i,key in enumerate(('position','velocity','acceleration')):
            r['body_reference'][i]=getattr(body,key);r['wheel_reference'][i]=getattr(wheels,key)
        r['actuator_force']=raw.actuator_force;r['qpos']=raw.qpos;r['qvel']=raw.qvel;r['qacc']=raw.qacc
        for i,side in enumerate(('left','right')):
            p,rotation=raw.wrists[side];r['wrists_world'][i,:3]=p;r['wrists_world'][i,3:]=rotation.reshape(-1)
        r['base_world'][:3]=raw.base_position;r['base_world'][3:]=raw.base_rotation.reshape(-1)
        accepted=self.recorder.offer(self.stream,self.row.tobytes())
        self.count+=1;self.drops+=not accepted
        return accepted


from recording import StreamTrace


from teleop_v2.body_evidence import _body_event_value,_clean_body_interval


class StreamBodyTrace(StreamTrace):
    def __init__(self,recorder,directory):
        metadata={'producer_normalization':'owned-body-interval-v1'}if callable(getattr(recorder,'offer_body_interval',None))else None
        super().__init__(recorder,directory,stream_metadata=metadata)
    def record(self,event):
        if event.get("kind")not in("guarded_motion_interval","guarded_region_request","guarded_region_cell_installed","guarded_park_stage","guarded_park_target_refreshed","guarded_brake_program","body_fault"):
            return super().record(_body_event_value(event))
        # Complete original vectors retain the same runtime-events stream.
        # Fault pre/post windows retain a bounded identity-linked summary only.
        import pickle
        from teleop_v2.diagnostics import sanitized
        deferred=event.get("kind")=="guarded_motion_interval"and "actuation_fenced_ns"in event and callable(getattr(self.recorder,"offer_body_interval",None))
        if deferred:
            # Serialize the immutable captured graph now. Only the EXISTING
            # isolated recorder normalizes it before durable evidence is written.
            ok=self.recorder.offer_body_interval(self.stream,event)
            clean=event
        else:
            clean=_clean_body_interval(event)if event.get("kind")=="guarded_motion_interval"else sanitized(_body_event_value(event))
            ok=self.recorder.offer(self.stream,pickle.dumps(clean,protocol=5))
        keys=("interval_id","upcoming_physics_revision","measurement_revision","measurement_ns",
            "checked_ns","boundary_ns","reference_step","region_identity","accepted","reason","brake_valid",
            "cell_id","minimum_margin_m","scope","ordinary_groups","operation_phase",
            "recorded_after_physics_revision","recorded_after_measurement_ns")
        summary={key:clean[key]for key in keys if key in clean}
        summary.update(kind=clean["kind"]+"_summary",original_stream=self.stream,original_kind=clean["kind"])
        if clean["kind"]=="body_fault":
            # A fault is already complete in runtime-events. Its original
            # reason/time plus measured revision link both incident windows.
            summary.update(reason=clean["reason"],now_ns=clean["now_ns"],context=clean["context"],
                observation_ns=clean["measured"]["sample_ns"],physics_revision=clean["measured"]["revision"])
        elif clean["kind"]=="guarded_motion_interval":summary["original_interval_id"]=clean["interval_id"]
        else:
            for key in("identity","request_identity","now_ns","received_ns","worker_finished_ns","worker_deadline_ns","park_event_id","stage","physics_revision","operation_generation","target_groups","program_identity","group"):
                if key in clean:summary[key]=clean[key]
            if clean["kind"]=="guarded_region_cell_installed":
                original=clean["event"]
                for key in("cell_id","pinned_cell_id","cache_size","cache_capacity","evicted_cell_ids"):
                    if key in original:summary[key]=original[key]
        if deferred:summary=sanitized(_body_event_value(summary))
        # A malformed/oversized summary is visible evidence loss, never authority.
        if len(json.dumps(summary,separators=(",",":"),allow_nan=False).encode())>4096:
            self.drops+=1;return False
        if self.tail:
            ok=self.incidents.record(summary)and ok;self.tail-=1
        else:self.incidents.pre.append(summary)
        self.drops+=not ok
        return ok
    def fault(self,reason,event,**kwargs):return super().fault(reason,_body_event_value(event),**kwargs)
