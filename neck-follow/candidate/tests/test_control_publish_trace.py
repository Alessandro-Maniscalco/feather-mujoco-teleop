import json
import pytest
from teleop_v2.control_publish_trace import ControlPublishTrace


def test_native_sender_trace_is_bounded_without_payloads_and_discloses_truncation(tmp_path):
    trace=ControlPublishTrace(2)
    for i in range(5):trace.record('send_actions',i*10,i*10+1,i*10+5,3,900,0,True)
    path=tmp_path/'trace.json'
    assert not path.exists()
    trace.save_after_close(path)
    result=json.loads(path.read_text())
    assert len(result['rows'])==2 and result['dropped']==3
    assert result['columns']==['sender','dequeued_ns','publish_started_ns','finished_ns','queued_after_dequeue','bytes','preceding_empty_polls','success','items']
    with pytest.raises(FileExistsError):trace.save_after_close(path)


@pytest.mark.parametrize('value',[0,True,16385,1.0])
def test_invalid_trace_limit_refuses(value):
    with pytest.raises(ValueError):ControlPublishTrace(value)


def test_streamed_publish_trace_keeps_originals_beyond_old_session_cap_and_reports_failed_append(tmp_path):
    class Journal:
        archive='/explicit-owned-archive';stream=7
        def __init__(self):self.records=[]
        def append(self,row):
            self.records.append(row)
            return len(self.records)!=16400
    journal=Journal();trace=ControlPublishTrace(journal=journal)
    for i in range(16410):trace.record('send_actions',i*10,i*10+1,i*10+5,3,900,0,True)
    path=tmp_path/'trace.json';trace.save_after_close(path);result=json.loads(path.read_text())
    assert len(journal.records)==16410 and journal.records[0][1]==0 and journal.records[-1][1]==164090
    assert result['schema']=='control-publish-spans-streamed-v1' and result['records']==16410
    assert result['dropped']==1 and len(result['debug_tail'])==64 and 'rows'not in result
    assert (result['archive'],result['stream'])==(journal.archive,journal.stream)
