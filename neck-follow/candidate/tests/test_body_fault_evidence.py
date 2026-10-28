"""A real body fault must retain its full stream and durable linked incident."""
import json,pickle,sys
from teleop_v2.model import PROJECT
from teleop_v2.body_runtime import BodyRuntime
from test_body_runtime import configuration,inputs
from test_body_physics_record import MemoryRecorder
sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
from body_recording import StreamBodyTrace


def test_body_fault_is_durable_with_exact_original_link_and_stop_survives(configuration,tmp_path):
    memory=MemoryRecorder();directory=tmp_path/'diagnostics';trace=StreamBodyTrace(memory,directory)
    try:
        with BodyRuntime(configuration,workers=False,trace=trace)as runtime:
            now=runtime.last_observation.sample_ns;s=runtime.supervisor
            assert s.connect('operator','fault-evidence-session',now,authenticated=True)
            runtime.external_fault('body_scene_or_tracking_drift',now)
            assert s.stop_latched and not s.healthy
            assert runtime.stats['trace_losses']==0
            events=[pickle.loads(raw)for raw in memory.records]
            full=next(e for e in events if e['kind']=='body_fault')
            trigger=next(e for e in events if e['kind']=='fault-trigger')
            assert full['measured']['sample_ns']==now
            assert full['measured']['qpos']==runtime.last_observation.qpos.tolist()
            assert trigger['epoch']=='fault-evidence-session'
            assert trigger['material_identity']==runtime.guard.identity
            linked=trigger['event']
            assert linked['kind']=='body_fault_link'
            assert linked['observation_ns']==now and linked['physics_revision']==runtime.plant.revision
            assert linked['last_commit_identity']==runtime.last_commit_identity
    finally:closed=trace.close()
    assert closed['incidents']['drained']if 'drained'in closed['incidents']else closed['incidents']['exit_code']==0
    queued=list((directory/'analysis-queue').glob('*.json'));assert len(queued)==1,closed
    task=json.loads(queued[0].read_text());incident=json.loads((directory/'incidents'/(task['id']+'.json')).read_text())
    assert incident['trigger']==linked
    assert incident['review_status']=='Needs review'
    summary=next(e for e in incident['pre']if e.get('kind')=='body_fault_summary')
    assert summary['original_kind']=='body_fault'and summary['original_stream']==closed['stream']
    assert summary['now_ns']==full['now_ns']and summary['reason']==full['reason']
    assert summary['observation_ns']==linked['observation_ns']and summary['physics_revision']==linked['physics_revision']
    assert 'measured'not in summary
