"""Actual2ms sink, all20+3 axes, exact original clock integers and off evidence."""
from pathlib import Path
import sys
import numpy as np
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_physics_record import decode,dtype_for,SCHEMA
from teleop_v2.domain import SourceTime
from test_body_runtime import configuration,OwnerRig,inputs
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'operator-app'))
from body_recording import StreamBodySubsteps


class MemoryRecorder:
    def __init__(self,accepted=True):self.records=[];self.accepted=accepted
    def stream(self,name,metadata):self.name=name;self.metadata=metadata;return 1
    def offer(self,stream,raw):
        assert stream==1 and type(raw)is bytes
        if self.accepted:self.records.append(raw)
        return self.accepted


def test_every_actual_disabled_step_records_complete_coherent_measurement_and_reference(configuration):
    with BodyRuntime(configuration,workers=False)as runtime:
        memory=MemoryRecorder();sink=StreamBodySubsteps(runtime,memory)
        runtime.step(runtime.last_observation.sample_ns)
        assert sink.count==15 and sink.drops==0 and len(memory.records)==15
        assert memory.metadata['encoding']==SCHEMA and memory.metadata['groups'][-1]=='wheels'
        last=decode(memory.records[-1]);o=runtime.last_observation;p=runtime.plant
        assert last['physics_revision']==15 and last['owner_cycle_index']==0
        assert last['original_ns']==o.sample_ns and last['simulation_time_ns']==round(o.simulation_time_s*1e9)
        assert last['simulation_time_s']==o.simulation_time_s
        assert np.array_equal(last['qpos'],o.qpos)and np.array_equal(last['qacc'],o.qacc)
        assert np.array_equal(last['body_measured'][0],o.qpos[p.body_qids])
        assert np.array_equal(last['wheel_measured'][1],o.qvel[p.wheel_dofs])
        assert np.array_equal(last['actuator_force'],o.actuator_force)
        assert np.array_equal(last['body_reference'][0],runtime.body.state.position)
        assert np.array_equal(last['wheel_reference'][0],runtime.wheels.state.position)
        assert last['last_commit']=='startup'and last['operation']['phase']=='disabled'
        assert not last['flags']['acquired_support_enabled']and not last['flags']['owner_support_enabled']
        assert all(a['source']is None and a['mode']=='hold'for a in last['authority'])
        assert [decode(row)['physics_revision']for row in memory.records]==list(range(1,16))
        with pytest.raises(ValueError,match='one_complete_body'):StreamBodySubsteps(runtime,memory)


def test_cached_original_source_time_above_float_precision_is_never_rounded_or_redated(configuration):
    with BodyRuntime(configuration,workers=False)as runtime:
        memory=MemoryRecorder();StreamBodySubsteps(runtime,memory)
        now=runtime.last_observation.sample_ns
        original=2**60+123;source=SourceTime('original-controller-clock',now-3,now,now+1_000_000_000,original_ns=original)
        runtime.committed_sources['left']=source
        runtime.step(now)
        for raw in memory.records:
            item=decode(raw)['authority'][0]
            assert item['source']['original_ns']==original
            assert item['source']['earliest_ns']==now-3 and item['source']['latest_ns']==now
            assert item['source']['clock_epoch']=='original-controller-clock'
            assert item['mode']=='hold'  # Diagnostic identity grants no movement.
        before=memory.records[0];runtime.last_observation.qpos[0]+=.1
        assert memory.records[0]==before


def test_park_after_release_records_original_local_operation_and_actual_zero_force_off(configuration):
    rig=OwnerRig(configuration)
    try:
        memory=MemoryRecorder();sink=StreamBodySubsteps(rig.runtime,memory)
        rig.enable();rig.disable();operation=rig.runtime.operations.operation
        rig.state('y',False);rig.advance(20)
        assert rig.runtime.operations.phase=='parked_disabled'
        decoded=[decode(raw)for raw in memory.records]
        parked=[r for r in decoded if r['operation']['phase']=='parked_disabled'and not r['flags']['acquired_support_enabled']]
        assert parked and sink.drops==0
        for row in parked:
            assert not row['flags']['owner_support_enabled']and not row['flags']['operator_enabled']
            assert np.all(row['actuator_force']==0)
            assert row['operation']['deadline_ns']==operation.deadline_ns
            assert row['operation']['recognized_ns']==operation.request.recognized_ns
            assert row['operation']['source_original_ns']==operation.request.source_original_ns
            assert len(row['operation_hash'])==64
        assert all(row['flags']['acquired_support_enabled']is False for row in parked)
    finally:rig.close()


def test_recorder_offer_loss_is_visible_and_never_retried_in_the_owner(configuration):
    with BodyRuntime(configuration,workers=False)as runtime:
        memory=MemoryRecorder(False);sink=StreamBodySubsteps(runtime,memory)
        runtime.step(runtime.last_observation.sample_ns)
        assert sink.count==15 and sink.drops==15 and memory.records==[]


def test_decoder_rejects_wrong_dimensions_truncated_rows_and_missing_source_binding(configuration):
    with pytest.raises(ValueError):dtype_for(30,28,23)
    with pytest.raises(ValueError):decode(bytes(dtype_for(30,29,23).itemsize-1))
    with BodyRuntime(configuration,workers=False)as runtime:
        memory=MemoryRecorder();StreamBodySubsteps(runtime,memory);runtime.step(runtime.last_observation.sample_ns)
        row=np.frombuffer(memory.records[0],dtype=dtype_for(30,29,23)).copy()
        row['authority'][0,0,0]=1;row['authority'][0,0,6]=20_000_000
        with pytest.raises(ValueError,match='local_park_binding'):decode(row.tobytes())
