"""Reproduce the recorded64-slot overflow and the already-selected256-slot capacity."""
import json,os,signal
import pytest
from teleop_v2.journal_archive import JournalArchive,read_rows

@pytest.mark.parametrize('compression',['raw','xz'])
@pytest.mark.parametrize('capacity,expected_drops',[(64,16),(256,0)])
def test_original_burst_is_retained_under_selected_capacity(tmp_path,capacity,expected_drops,compression):
    archive=JournalArchive(tmp_path/'archive',compression=compression,min_free_bytes=0,quota_bytes=1024**2,ring_capacity=capacity)
    try:
        stream,ring=archive.register('actual-source-burst',capacity=archive.ring_capacity,max_payload=8192)
        os.kill(archive.process.pid,signal.SIGSTOP)
        accepted=[ring.append(dict(original_sequence=i,original_ns=1000+i,payload='x'*3800))for i in range(80)]
        assert accepted.count(False)==expected_drops
        os.kill(archive.process.pid,signal.SIGCONT)
        receipt=archive.seal(stream,source_quiescent=True)
        assert receipt['counters']['dropped']==expected_drops
        assert receipt['complete']is(expected_drops==0)
    finally:
        if archive.process.is_alive():os.kill(archive.process.pid,signal.SIGCONT)
        closed=archive.close()
    assert closed['exit_code']==0 and not closed['forced']
    if not expected_drops:
        rows=list(read_rows(receipt,tmp_path/'archive'))
        assert [r['original_sequence']for r in rows]==list(range(80))
