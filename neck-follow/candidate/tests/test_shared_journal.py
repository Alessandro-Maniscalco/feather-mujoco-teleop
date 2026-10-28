"""Actual child-death and interrupted-commit controls for creator-owned evidence."""
import multiprocessing as mp
import os
import signal
import time

import pytest

from teleop_v2.shared_journal import SharedJournal
from teleop_v2.shared_slot import SharedFlag


def writer(journal, ready, interrupt):
    journal.append(["complete",1])
    if interrupt:
        store=journal._store
        def stopped_commit(offset,value):
            if offset==0:
                ready.set();os.kill(os.getpid(),signal.SIGSTOP)
                while True:time.sleep(.01)
            store(offset,value)
        journal._store=stopped_commit
        journal.append(["uncommitted",2])
    else:
        journal.append(["complete",2]);ready.set()
        while True:time.sleep(.01)


@pytest.mark.parametrize("interrupt",[False,True])
def test_committed_prefix_survives_owned_writer_death(interrupt):
    journal=SharedJournal(4096,8);ready=SharedFlag()
    child=mp.get_context('spawn').Process(target=writer,args=(journal,ready,interrupt))
    child.start()
    try:
        assert ready.wait(3)
        child.kill();child.join(2);assert child.exitcode==-signal.SIGKILL
        receipt=journal.snapshot()
        assert receipt['rows']==([["complete",1]] if interrupt else [["complete",1],["complete",2]])
        assert receipt['records']==(1 if interrupt else 2) and receipt['commit_unchanged']
        assert bool(receipt['tail_in_progress_bytes']) is interrupt
    finally:
        if child.is_alive():child.kill();child.join(2)
        journal.close()


def test_journal_freezes_values_and_reports_bounded_exhaustion_without_wrap():
    journal=SharedJournal(4096,2)
    try:
        value=['original',1];assert journal.append(value);value[0]='mutated'
        assert journal.append(['second',2]) and not journal.append(['third',3])
        receipt=journal.snapshot()
        assert receipt['rows']==[['original',1],['second',2]] and receipt['dropped']==1
        assert receipt['records']==2 and not receipt['tail_in_progress_bytes']
    finally:journal.close()


def test_oversize_never_publishes_and_corrupt_commit_is_refused():
    journal=SharedJournal(4096,8)
    try:
        assert not journal.append('x'*2049)
        assert journal.snapshot()['records']==0 and journal.snapshot()['dropped']==1
        journal._store(0,(1<<32)|4097)
        with pytest.raises(ValueError,match='commit_header'):journal.snapshot()
    finally:journal.close()


def test_a_new_writer_cannot_silently_resume_old_shared_storage():
    journal=SharedJournal(4096,8)
    clone=None
    try:
        assert journal.append(['one'])
        clone=object.__new__(SharedJournal);clone.__setstate__(journal.__getstate__())
        with pytest.raises(RuntimeError,match='restart'):clone.append(['two'])
    finally:
        # Both local views name one creator-owned region; close only the
        # duplicate mapping here, leaving the creator to unlink it once.
        if clone is not None:clone._memory.close();clone._closed=True
        journal.close()
