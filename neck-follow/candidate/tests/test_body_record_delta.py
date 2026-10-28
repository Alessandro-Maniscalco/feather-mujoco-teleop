"""The existing lossless codec must retain real complete-body originals."""
import time
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.stream_recording import StreamingRecorder,read_records
from teleop_v2.body_physics_record import decode,SCHEMA
from test_body_runtime import configuration,inputs
from test_body_physics_record import MemoryRecorder,StreamBodySubsteps


def test_actual_body_records_roundtrip_bit_exactly_through_delta_and_rotation(configuration,tmp_path):
    with BodyRuntime(configuration,workers=False)as runtime:
        memory=MemoryRecorder();StreamBodySubsteps(runtime,memory)
        runtime.step(runtime.last_observation.sample_ns)
        runtime.step(runtime.last_observation.sample_ns)
    recorder=StreamingRecorder(tmp_path/'originals',capacity=8,max_payload=32768,
        min_free_bytes=1,segment_bytes=8192)
    try:
        stream=recorder.stream('complete-body-originals',{'encoding':SCHEMA})
        for raw in memory.records:
            while recorder.ring.load(0)-recorder.ring.load(8)>=recorder.ring.capacity:time.sleep(.001)
            assert recorder.offer(stream,raw)
        assert recorder.close()['drained']
        restored=[raw for _,sid,raw in read_records(recorder.directory)if sid==stream]
        assert restored==memory.records
        assert [decode(raw)['physics_revision']for raw in restored]==list(range(1,31))
        assert any(b'TV2D'in p.read_bytes()for p in recorder.directory.glob('*.tv2r'))
        assert len(list(recorder.directory.glob('*.tv2r')))>1
    finally:recorder.close()
