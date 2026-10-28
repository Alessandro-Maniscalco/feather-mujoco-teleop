"""Bounded process-stage diagnostics never substitute for a clean child exit."""
from pathlib import Path
import json,os,sys,time
from multiprocessing.util import Finalize
import pytest
from teleop_v2.workers import LatestWorker,Job

def finalizer_delay(path):
    Path(path).write_text('process_finalizer_entered\n');time.sleep(.5)

def shutdown_factory(mode,marker):
    if mode=='init_failure':raise ValueError('expected_initialization_failure')
    if mode=='process_finalizer':Finalize(None,finalizer_delay,args=(marker,),exitpriority=0)
    if mode=='worker_finally':
        outgoing=sys._getframe(1).f_locals['outgoing']
        outgoing.cancel_join_thread=lambda:(Path(marker).write_text('worker_finally_entered\n'),time.sleep(.5))
    def compute(value):
        if mode=='compute':Path(marker).write_text('compute_entered\n');time.sleep(.5)
        return value
    return compute

def wait(predicate):
    deadline=time.monotonic()+2
    while not predicate():
        if time.monotonic()>deadline:raise TimeoutError('bounded_worker_peer_marker')
        time.sleep(.001)

@pytest.mark.parametrize('mode',['clean','compute','worker_finally','process_finalizer','init_failure'])
def test_shutdown_stage_receipts_distinguish_blocking_location(mode,tmp_path):
    marker=tmp_path/'stage';w=LatestWorker(shutdown_factory,mode,str(marker))
    try:
        assert w.ready.wait(5)
        assert all(value.value==0 for value in w.shutdown_times) if mode!='init_failure' else True
        if mode=='compute':
            assert w.submit(Job('blocked',time.monotonic_ns()+2_000_000_000,1));wait(marker.exists)
        before=time.monotonic_ns();receipt=w.close(timeout_s=.2 if mode in ('clean','init_failure') else .05)
        assert time.monotonic_ns()-before<600_000_000
        trace=receipt['shutdown']
        assert trace['close_started_ns']<=trace['stop_published_ns']<=trace['initial_join_finished_ns']<=trace['close_finished_ns']
        if mode=='clean':
            assert receipt['exit_code']==0 and receipt['forced'] is False
            assert trace['close_started_ns']<=trace['stop_observed_ns']<=trace['worker_finally_started_ns']<=trace['worker_finally_finished_ns']<=trace['initial_join_finished_ns']
            assert receipt['health']==1
        elif mode=='init_failure':
            assert receipt['health']==-1 and trace['stop_observed_ns']==0
            assert trace['worker_finally_started_ns']>0 and trace['worker_finally_finished_ns']>=trace['worker_finally_started_ns']
        else:
            assert receipt['forced'] is True and receipt['exit_code']!=0 and not w.process.is_alive()
            if mode=='compute':assert trace['stop_observed_ns']==trace['worker_finally_started_ns']==trace['worker_finally_finished_ns']==0
            elif mode=='worker_finally':
                assert marker.exists() and trace['stop_observed_ns']>0 and trace['worker_finally_started_ns']>0
                assert trace['worker_finally_finished_ns']==0
            else:
                assert marker.exists() and trace['stop_observed_ns']>0 and trace['worker_finally_finished_ns']>0
                # Same forced/-15/healthy signature can occur AFTER the worker
                # loop and finally have completed; health alone cannot locate it.
                assert receipt['health']==1
        assert w.close() is receipt and w.close()['shutdown']==trace
        assert not w.submit(Job('after-close',time.monotonic_ns()+1_000_000_000,None))
        directory=os.environ.get('TELEOP_WORKER_SHUTDOWN_REPORT_DIR')
        if directory:Path(directory,f'{mode}-receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    finally:w.close()
