"""Retention isolation and GC lifecycle; no timing or actuator claim."""
import gc
from pathlib import Path
import pickle
import sys
import weakref

import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from owner_heap import FrozenHistory,StartupHeap


def test_archive_snapshots_mutation_and_reads_without_retaining_object_graph():
    archive=FrozenHistory(max_records=3,max_record_bytes=1024,max_total_bytes=2048)
    row={"original_ns":17,"values":[1,2],"wire":b"exact"}
    assert archive.append(row)
    row['values'].append(3)
    saved=archive[0];saved['values'].clear()
    assert archive[0]=={"original_ns":17,"values":[1,2],"wire":b"exact"}
    assert all(type(x) is bytes and not gc.is_tracked(x) for x in archive._rows)
    assert archive[:]==list(archive)


@pytest.mark.parametrize('bound',["count","row","total"])
def test_archive_exhaustion_preserves_prior_rows_and_reports_loss(bound):
    row={'x':'a'*100};size=len(pickle.dumps(row,protocol=5))
    archive=FrozenHistory(max_records=1 if bound=='count' else 3,
        max_record_bytes=size if bound=='row' else 4096,
        max_total_bytes=size if bound=='total' else 8192)
    assert archive.append(row)
    rejected={'x':'b'*200} if bound=='row' else {'x':'b'*100}
    assert not archive.append(rejected)
    assert list(archive)==[row] and archive.dropped==1 and archive.total_bytes==size


def test_startup_freeze_is_process_scoped_and_keeps_automatic_gc_enabled():
    import subprocess
    import json
    code = """
import gc,json,sys
sys.path.insert(0,'tools')
from owner_heap import StartupHeap
before=gc.get_freeze_count()
threshold=gc.get_threshold()
heap=StartupHeap('frozen-startup')
heap.prepare(disarmed=True)
assert gc.isenabled() and gc.get_threshold()==threshold
assert gc.get_freeze_count()>before
receipt=heap.close()
assert gc.get_freeze_count()>=before
assert receipt['release_boundary']=='dedicated process exit'
print(json.dumps(receipt))
"""
    result=subprocess.run([sys.executable,'-c',code],cwd=Path(__file__).resolve().parents[1],
        text=True,capture_output=True,timeout=10,check=True)
    receipt=json.loads(result.stdout)
    assert receipt['automatic_gc_enabled'] and receipt['closed']


def test_heap_rejects_active_or_repeated_preparation_without_changing_gc_policy():
    heap=StartupHeap('automatic')
    frozen=gc.get_freeze_count()
    with pytest.raises(ValueError):heap.prepare(disarmed=False)
    heap.prepare(disarmed=True)
    with pytest.raises(ValueError):heap.prepare(disarmed=True)
    heap.close()
    assert gc.get_freeze_count()==frozen
