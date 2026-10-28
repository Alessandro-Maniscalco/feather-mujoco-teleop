from pathlib import Path
import multiprocessing as mp,threading,time
from queue import Empty,Full
import pytest
from teleop_v2.shared_frame_fifo import SharedFrameFifo,HEADER,FRAME,MESSAGE_LIMIT
from teleop_v2.atomic_queue import AtomicMessageTooLarge


def consume_large(q, result):
    import hashlib
    deadline=time.monotonic()+5
    try:
        while True:
            try:value=q.get_nowait();break
            except Empty:
                if time.monotonic()>=deadline:raise TimeoutError('large_frame_fixture')
                time.sleep(.001)
        result.send((len(value),hashlib.sha256(value).hexdigest(),q.message_limit))
    finally:q.close();result.close()


def test_explicit_large_frame_limit_survives_spawn_without_changing_default():
    import hashlib
    from teleop_v2.shared_frame_fifo import MAX_MESSAGE_LIMIT
    q=SharedFrameFifo(2,message_limit=MAX_MESSAGE_LIMIT);ctx=mp.get_context('spawn')
    parent,child=ctx.Pipe(False);process=ctx.Process(target=consume_large,args=(q,child));process.start();child.close()
    try:
        original=b'p'*1_048_576+b'm'*16_388;q.put_nowait(original)
        assert parent.poll(6)and parent.recv()==(len(original),hashlib.sha256(original).hexdigest(),MAX_MESSAGE_LIMIT)
        process.join(2);assert process.exitcode==0
        assert q.receipt()['published']==q.receipt()['consumed']==1
    finally:
        if process.is_alive():process.kill();process.join(1)
        parent.close();q.close()
    default=SharedFrameFifo(2)
    try:
        assert default.message_limit==4096
        with pytest.raises(AtomicMessageTooLarge):default.put_nowait(original)
    finally:default.close()

def consume(q,result):
    rows=[];until=time.monotonic()+5
    try:
        while len(rows)<80 and time.monotonic()<until:
            try:rows.append(q.get_nowait())
            except Empty:time.sleep(.001)
        result.send(rows)
    finally:q.close();result.close()

def interrupted(q,ready,finish,after_commit):
    original=q._store
    def store(offset,value):
        if offset==0 and value==2:
            if after_commit:original(offset,value)
            ready.set();finish.wait(5)
            if after_commit:return
        original(offset,value)
    q._store=store
    try:q.put_nowait(['committed',1]);q.put_nowait(['second',2])
    finally:q.close()

def test_spawned_consumer_copies_immutable_originals_in_order_without_a_parent_feeder():
    before={t.ident for t in threading.enumerate()};q=SharedFrameFifo(128);ctx=mp.get_context('spawn');parent,child=ctx.Pipe(False);process=ctx.Process(target=consume,args=(q,child));process.start();child.close()
    try:
        for i in range(80):
            value=[i,{'original_ns':i*16666667}];q.put_nowait(value);value[1]['original_ns']=-1
        assert parent.poll(6);assert parent.recv()==[[i,{'original_ns':i*16666667}]for i in range(80)]
        process.join(2);assert process.exitcode==0
        assert q.receipt()['published']==q.receipt()['consumed']==80
        assert {t.ident for t in threading.enumerate()}==before
    finally:
        if process.is_alive():process.kill();process.join(1)
        parent.close();q.close()

@pytest.mark.parametrize('after_commit',[False,True])
def test_producer_death_exposes_only_complete_committed_prefix(after_commit):
    ctx=mp.get_context('spawn');q=SharedFrameFifo(8);ready=ctx.Event();finish=ctx.Event();process=ctx.Process(target=interrupted,args=(q,ready,finish,after_commit));process.start()
    try:
        assert ready.wait(5);process.kill();process.join(2)
        assert q.get_nowait()==['committed',1]
        if after_commit:assert q.get_nowait()==['second',2]
        with pytest.raises(Empty):q.get_nowait()
    finally:
        if process.is_alive():process.kill();process.join(1)
        q.close()

@pytest.mark.parametrize('fault',['crc','sequence','length'])
def test_bad_frame_fails_before_consumer_acknowledgment(fault):
    q=SharedFrameFifo(8)
    try:
        q.put_nowait(['original',7]);size,sequence,crc=FRAME.unpack(bytes(q.memory.buf[HEADER:HEADER+FRAME.size]))
        if fault=='crc':q.memory.buf[HEADER+FRAME.size]^=1
        elif fault=='sequence':q.memory.buf[HEADER:HEADER+FRAME.size]=FRAME.pack(size,sequence+1,crc)
        else:q.memory.buf[HEADER:HEADER+FRAME.size]=FRAME.pack(MESSAGE_LIMIT+1,sequence,crc)
        with pytest.raises(ValueError,match='shared_frame_fifo_frame'):q.get_nowait()
        assert q.receipt()['consumed']==0 and q.receipt()['pending']==1
    finally:q.close()

def test_many_wraps_never_replace_an_unread_message_and_all_writers_stay_nonblocking():
    q=SharedFrameFifo(8)
    try:
        for block in range(100):
            for i in range(8):q.put_nowait((block,i))
            with pytest.raises(Full):q.put_nowait('no overwrite')
            assert [q.get_nowait()for _ in range(8)]==[(block,i)for i in range(8)]
        q.producer_lock.acquire()
        try:
            with pytest.raises(Full):q.put_nowait('no wait')
        finally:q.producer_lock.release()
        assert q.receipt()['published']==800 and q.receipt()['slot_overwrites']==0
    finally:q.close()

def test_foreign_consumer_thread_cannot_take_an_original_message():
    q=SharedFrameFifo(8);errors=[]
    try:
        q.put_nowait(1);assert q.get_nowait()==1;q.put_nowait(2)
        def take():
            try:q.get_nowait()
            except RuntimeError as e:errors.append(str(e))
        thread=threading.Thread(target=take);thread.start();thread.join(1)
        assert errors==['shared_frame_fifo_one_consumer_thread_required']and q.get_nowait()==2
    finally:q.close()

def test_size_rejection_and_closed_handles_cannot_publish_or_consume():
    q=SharedFrameFifo(8)
    try:
        with pytest.raises(AtomicMessageTooLarge):q.put_nowait(b'x'*4096)
        assert q.receipt()['published']==0
    finally:q.close()
    for call in(q.get_nowait,q.qsize,q.receipt,lambda:q.put_nowait(1)):
        with pytest.raises(RuntimeError,match='closed'):call()

def test_large_queues_use_one_mapping_and_release_file_descriptors():
    warm=SharedFrameFifo(512);warm.close();before=len(list(Path('/proc/self/fd').iterdir()))
    for _ in range(30):
        q=SharedFrameFifo(512)
        assert len(list(Path('/proc/self/fd').iterdir()))<=before+6
        q.close()
    assert len(list(Path('/proc/self/fd').iterdir()))==before
