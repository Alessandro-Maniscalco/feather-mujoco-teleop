import json
import time

from teleop_v2.diagnostics import TraceSink


def until(predicate, seconds=4):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(.01)
    assert predicate(), "condition did not become true"


def test_T28_exact_guard_durable_dispatch_coalescing_and_restart(tmp_path):
    sink = TraceSink(tmp_path)
    until(lambda: sink.health.value == 1)
    event = {"source_ns": 123, "received_ns": 456, "stage": "before_guard", "q": [1, 2],
             "password": 'synthetic-test-password'}
    sink.record(event)
    event["q"][0] = 99
    trigger = {"source_ns": 123, "trip_ns": 200000123, "age_ns": 200000000, "phase": "pursuing"}
    sink.fault("input_expired", trigger, epoch="session-1", material_identity="model-a")
    sink.fault("input_expired", trigger, epoch="session-1", material_identity="model-a")
    until(lambda: len(list((tmp_path / "incidents").glob("*-capture-2.json"))) == 1)
    result = sink.close()
    assert result["exit_code"] == 0 and not result["forced"]
    queues = list((tmp_path / "analysis-queue").glob("*.json"))
    assert len(queues) == 1
    task = json.loads(queues[0].read_text())
    incident = json.loads((tmp_path / "incidents" / (task["id"] + ".json")).read_text())
    assert incident["count"] == 2
    assert incident["review_status"] == "Needs review"
    assert incident["trigger"] == trigger
    assert incident["pre"][0]["q"] == [1, 2]
    assert incident["pre"][0]["password"] == "[REDACTED]"
    restarted = TraceSink(tmp_path)
    until(lambda: restarted.health.value == 1)
    assert queues[0].exists()
    restarted.close()


def test_T28_slow_writer_and_full_queue_never_wait_for_disk(tmp_path):
    sink = TraceSink(tmp_path, normal_capacity=2, write_delay_s=.5)
    until(lambda: sink.health.value == 1)
    start = time.monotonic()
    for n in range(100):
        sink.record({"sequence": n, "source_ns": n})
    elapsed = time.monotonic() - start
    assert elapsed < .1  # a single disk stall is 500 ms
    assert sink.drops > 0
    assert sink.fault("guard", {"trip_ns": 123}, epoch="1", material_identity="a")
    until(lambda: bool(list((tmp_path / "analysis-queue").glob("*.json"))))
    result = sink.close(timeout_s=.1)
    assert result["capture_drops"] > 0


def test_T28_writer_failure_and_nonfinite_input_are_visible(tmp_path):
    blocked = tmp_path / "not-a-directory"
    blocked.write_text("existing file")
    sink = TraceSink(blocked)
    until(lambda: sink.health.value == -1)
    assert not sink.record({"bad": float("nan")})
    result = sink.close()
    assert result["writer_health"] == -1
    assert result["capture_drops"] == 1


def test_T28_tail_is_durable_before_writer_shutdown(tmp_path):
    sink = TraceSink(tmp_path)
    try:
        until(lambda: sink.health.value == 1)
        assert sink.fault("guard", {"trip_ns": 123}, epoch="1", material_identity="a")
        until(lambda: sink.durable_faults.value == 1)
        for n in range(8):
            assert sink.record({"sample": n})
        until(lambda: sink.processed_events.value == 8)
        task = json.loads(next((tmp_path / "analysis-queue").glob("*.json")).read_text())
        tail_path = tmp_path / task["tail_evidence"]
        before = tail_path.read_bytes()
        tail = json.loads(before)
        assert tail["complete"] and tail["missing_events"] == 0
        assert [row["sample"] for row in tail["post"]] == list(range(8))
        assert sink.process.is_alive()
    finally:
        receipt = sink.close()
    assert receipt["capture_complete"]
    assert tail_path.read_bytes() == before


def test_T28_recurrence_preserves_superseded_partial_tail(tmp_path):
    sink = TraceSink(tmp_path)
    try:
        until(lambda: sink.health.value == 1)
        assert sink.fault("guard", {"trip_ns": 1}, epoch="1", material_identity="a")
        until(lambda: sink.durable_faults.value == 1)
        assert sink.record({"sample": 0})
        until(lambda: sink.processed_events.value == 1)
        assert sink.fault("guard", {"trip_ns": 2}, epoch="1", material_identity="a")
        until(lambda: sink.durable_faults.value == 2)
        prior = json.loads(next((tmp_path / "incidents").glob("*-tail-1.json")).read_text())
        assert prior["post"] == [{"sample": 0}]
        assert not prior["complete"] and prior["missing_events"] == 7
    finally:
        sink.close()
    latest = json.loads(next((tmp_path / "incidents").glob("*-tail-2.json")).read_text())
    assert latest["post"] == [] and latest["missing_events"] == 8


def test_managed_feeders_exist_before_first_real_fault_and_remain_same(tmp_path):
    import os,subprocess,sys
    from teleop_v2.lifetime import service_command
    script=tmp_path/'prepared_feeders.py'
    script.write_text("""
import threading,time,json,sys
from pathlib import Path
from teleop_v2.diagnostics import TraceSink
from teleop_v2.lifetime import ensure_owned_scope
if __name__=='__main__':
    scope=ensure_owned_scope();sink=TraceSink(Path(sys.argv[1])/'incidents')
    ids=sink.prepare_feeders(disarmed=True)
    assert len(set(ids))==2 and all(tid is not None for tid in ids)
    before={t.native_id for t in threading.enumerate()}
    assert sink.fault('fixture',{'trip_ns':123},epoch='fixture',material_identity='model')
    end=time.monotonic()+3
    while sink.durable_faults.value!=1:
        assert time.monotonic()<end;time.sleep(.002)
    for i in range(8):assert sink.record({'sample':i})
    end=time.monotonic()+3
    while sink.pending_tails.value or sink.durable_faults.value!=1:
        assert time.monotonic()<end;time.sleep(.002)
    assert {t.native_id for t in threading.enumerate()}==before
    receipt=sink.close();assert receipt['capture_complete'],receipt
    assert scope.registrations[0]['pid']==sink.process.pid
    Path(sys.argv[1],'prepared.json').write_text(json.dumps({'ids':ids,'receipt':receipt}))
""")
    command=service_command([sys.executable,str(script),str(tmp_path)],tmp_path,max_runtime_s=15)
    result=subprocess.run(command,capture_output=True,timeout=10)
    assert result.returncode==0,(result.stderr.decode(),(tmp_path/'service.stderr').read_text())
    assert json.loads((tmp_path/'prepared.json').read_text())['receipt']['capture_complete']


def test_fault_tail_recovers_exact_original_events_delivered_before_fault_bundle(tmp_path):
    from queue import Empty
    from teleop_v2.diagnostics import _writer,canonical
    from teleop_v2.shared_slot import AtomicValue,SharedFlag
    events=[dict(type='event',serial=i+1,event={'sample':i})for i in range(8)]
    fault=dict(type='fault',id='fixture',key='fixture',fault='fixture',trigger={'trip_ns':123},
               pre=[],capture_drops=0,after_serial=0)
    class Normal:
        def get(self,timeout):
            if not events:raise Empty
            return canonical(events.pop(0))
    class Critical:
        calls=0
        def get_nowait(self):
            self.calls+=1
            if self.calls!=3:raise Empty
            return canonical(fault)
    health=AtomicValue(0);closing=SharedFlag();closing.set()
    processed,done,durable,pending=(AtomicValue(0)for _ in range(4))
    _writer(str(tmp_path),Normal(),Critical(),health,closing,AtomicValue(8),AtomicValue(1),
            processed,done,durable,pending,max_events=100,max_incidents=10,max_faults=10,write_delay_s=0)
    tail=json.loads((tmp_path/'incidents/fixture-tail-1.json').read_text())
    assert tail['complete']and tail['missing_events']==0 and [x['sample']for x in tail['post']]==list(range(8))
    assert processed.value==8 and done.value==durable.value==1 and pending.value==0 and health.value==1
