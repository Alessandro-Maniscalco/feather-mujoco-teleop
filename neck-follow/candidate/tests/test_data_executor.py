"""Bounded data tasks retain their pre-admission thread identity."""
import threading
import sys
from pathlib import Path
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from data_executor import DataExecutor


def test_serial_reconstruction_keeps_one_thread_and_owner_never_waits():
    executor=DataExecutor();entered=threading.Event();release=threading.Event();ids=[]
    def work():
        ids.append(threading.get_native_id());entered.set();release.wait(2)
    first=executor.submit(work)
    assert entered.wait(1) and first.is_alive()
    with pytest.raises(RuntimeError,match='single_healthy'):executor.submit(work)
    assert executor.close()['complete'] is False
    release.set();first.join(1)
    assert not first.is_alive()
    assert executor.close()['complete']
    assert ids==[executor.thread.native_id]


def test_serial_success_and_failure_are_visible_without_replacing_thread():
    executor=DataExecutor();ids=[]
    try:
        for _ in range(3):
            task=executor.submit(lambda:ids.append(threading.get_native_id()))
            task.join(1);assert not task.is_alive() and task.error is None
        def failed():raise OSError('not logged')
        task=executor.submit(failed);task.join(1)
        assert task.error=='OSError'
        with pytest.raises(RuntimeError,match='single_healthy'):executor.submit(lambda:None)
        assert ids==[executor.thread.native_id]*3
    finally:
        receipt=executor.close()
    assert receipt==dict(complete=True,task_error='OSError')


def test_nonowner_submission_is_rejected():
    executor=DataExecutor();errors=[]
    def foreign():
        try:executor.submit(lambda:None)
        except RuntimeError as error:errors.append(str(error))
    thread=threading.Thread(target=foreign);thread.start();thread.join(1)
    assert len(errors)==1 and executor.task is None
    assert executor.close()['complete']
