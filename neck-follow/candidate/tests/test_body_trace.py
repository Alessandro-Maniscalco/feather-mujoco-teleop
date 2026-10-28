"""Actual complete-body events must survive the selected streaming adapter."""
import pickle,sys
from teleop_v2.model import PROJECT
from teleop_v2.body_runtime import BodyRuntime
from test_body_runtime import configuration,inputs
from test_body_physics_record import MemoryRecorder
sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
from body_recording import StreamBodyTrace as SelectedTrace


def test_actual_startup_certificate_is_retained_without_trace_loss(configuration,tmp_path):
    recorder=MemoryRecorder();trace=SelectedTrace(recorder,tmp_path/'incidents')
    try:
        with BodyRuntime(configuration,workers=False,trace=trace)as runtime:
            assert runtime.stats['trace_losses']==0
            events=[pickle.loads(raw)for raw in recorder.records]
            startup=next(e for e in events if e['kind']=='body_startup')
            assert startup['certificate']['accepted']
            assert len(startup['certificate']['origin_qpos'])==30
    finally:trace.close()


def test_diagnostic_exception_cannot_prevent_stop_and_supported_hold(configuration):
    class BrokenTrace:
        def record(self,_):return True
        def fault(self,*_,**__):raise ValueError('declared_test_diagnostic_failure')
    with BodyRuntime(configuration,workers=False,trace=BrokenTrace())as runtime:
        s=runtime.supervisor;now=runtime.last_observation.sample_ns
        assert s.connect('operator','fault-test',now,authenticated=True)
        runtime.external_fault('declared_test_fault',now)
        assert s.stop_latched and not s.healthy
        assert runtime.body.at_rest and runtime.wheels.at_rest
        assert runtime.stats['trace_losses']==1 and 'declared_test_fault'in runtime._guard_latched
