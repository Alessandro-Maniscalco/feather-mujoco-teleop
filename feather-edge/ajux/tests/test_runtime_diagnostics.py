"""Persistent trace integrity/failure tests. Never import/open robot hardware."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

from feather_teleop_ajux.runtime_diagnostics import RuntimeDiagnostics,emit


def test_records_are_value_copies_and_source_times_are_preserved(tmp_path):
    trace=RuntimeDiagnostics(tmp_path)
    data={'position':.1,'observed_s':10.}
    trace.record('joint_feedback',7,joint=data)
    data['position']=100.
    trace.close()
    rows=[json.loads(line) for p in tmp_path.glob('*.jsonl') for line in p.read_text().splitlines()]
    sample=next(r for r in rows if r.get('event')=='joint_feedback')
    assert sample['identity']==7 and sample['joint']=={'position':.1,'observed_s':10.}
    assert next(r for r in rows if r.get('event')=='trace_end')['dropped']==0


def test_broken_logging_does_not_change_control_caller():
    class Broken:
        def record(self,*a,**kw):raise OSError('disk unavailable')
    diagnostics=RuntimeDiagnostics(trace=Broken())
    diagnostics.record('sample',1)
    assert diagnostics.errors==1
    owner=SimpleNamespace(diagnostics=Broken())
    emit(owner,'sample',1)
    assert owner._diagnostic_errors==1


def test_disabled_logging_starts_no_writer(monkeypatch):
    monkeypatch.delenv('TELEOP_TRACE_DIR',raising=False)
    trace=RuntimeDiagnostics();trace.record('sample',1);trace.close()
    assert trace.status()['enabled'] is False and trace.trace.queue.empty()


def test_fake_owner_writes_and_rejections_are_continuously_recorded(tmp_path):
    p=Path(__file__).parents[2]/'handoff/sdk020_rehearsal.py'
    spec=importlib.util.spec_from_file_location('diagnostic_fixture',p)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    owner=module.FakeOwner();bridge=owner.bridge();trace=RuntimeDiagnostics(tmp_path);bridge.diagnostics=trace
    try:
        bridge.bind_session('fixture');bridge.start_watchdog()
        bridge.submit('fixture',1,owner.goals(),owner.now+.1)
        owner.now+=.2
        bridge.tick()
        assert not bridge.state()['active'] and owner.stops
    finally:bridge.close();trace.close()
    rows=[json.loads(line) for p in tmp_path.glob('*.jsonl') for line in p.read_text().splitlines()]
    submit=next(r for r in rows if r.get('event')=='sdk_target_submitted')
    assert submit['identity']==1 and submit['validation_ns']>=0 and submit['sdk_write_ns']>=0
    assert submit['operator_session']=='fixture'
    assert any('hold' in r.get('event','') or 'stop' in r.get('event','') for r in rows)
    assert any(r.get('event')=='joint_feedback' for r in rows)
    assert not any(k in r for r in rows for k in ('token','password','lease','raw_packet'))
