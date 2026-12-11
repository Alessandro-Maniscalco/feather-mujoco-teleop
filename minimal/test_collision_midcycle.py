"""Task-local checks for bounded collision polling inside one native owner row."""
import os,time
from pathlib import Path

import numpy as np

from native_driver.sdk import Driver
from runtime import configuration
from types import SimpleNamespace
from collision import CollisionResult
from test_runtime import rig,target

CANDIDATE=Path(os.environ['TELEOP_MINIMAL_TEST_CANDIDATE'])


class ClearMonitor:
    """Minimal deterministic adapter for exercising runtime checkpoint wiring."""
    def __init__(self,rt,signal=None):
        self.rt=rt;self.signal=signal;self.calls=0;self.accepted=0;self.latest=None
    def submit(self,qpos,*,sample_ns,revision,simulation_s,now_ns):
        self.latest=(sample_ns,revision,simulation_s);self.accepted+=1;return True
    def poll(self,now_ns=None,*,horizon_ns=None,lookahead_ns=None):
        self.calls+=1
        if self.calls==3 and self.signal is not None:self.signal(self.rt.native.driver)
        sample_ns,revision,simulation_s=self.latest or (self.rt.last_observation.sample_ns,
            self.rt.last_observation.revision,self.rt.last_observation.simulation_time_s)
        deadline=sample_ns+80_000_000;now=time.monotonic_ns() if now_ns is None else now_ns
        if lookahead_ns is not None: now+=lookahead_ns
        elif horizon_ns is not None: now=horizon_ns
        hold=now>=deadline
        self.accepted+=1
        return SimpleNamespace(hold=hold,reason='collision_coverage_stale' if hold else 'clear',
            revision=revision,sample_ns=sample_ns,simulation_s=simulation_s,checked_ns=time.monotonic_ns(),
            coverage_deadline_ns=deadline,result=CollisionResult(True,'clear','measured',None,.1,1,1),
            started_ns=None,received_ns=None,awaiting_new_epoch=False,epoch_establishment_deadline_ns=0)
    def evidence(self):return dict(latest_attempt=None)
    def close(self):return dict(closed=True)


def test_midcycle_checkpoints_keep_one_exact_twenty_interval_row_and_refresh_only_from_sample():
    plant=configuration(CANDIDATE).plant()
    assert plant.enable_support()
    driver=Driver(plant,collision=False)
    initial_revision=plant.revision
    initial_simulation=plant.data.time
    checkpoints=[]
    try:
        # With at least 20 ms of injected waits, the original deadline
        # cannot last through the row. Check early enough that scheduler
        # oversleep on macOS is unlikely to consume the initial window.
        original_deadline = time.monotonic_ns()+16_000_000
        driver.set_collision_coverage(original_deadline)
        def checkpoint(sample):
            assert sample['revision']==initial_revision+sample['step_count']
            assert sample['sample_ns']<=time.monotonic_ns()
            assert sample['qpos'].shape==(plant.model.mj.nq,)
            checkpoints.append(dict(step_count=sample['step_count'],revision=sample['revision'],
                sample_ns=sample['sample_ns'],simulation_s=sample['simulation_s'],qpos=sample['qpos'].copy()))
            driver.set_collision_coverage(sample['sample_ns']+80_000_000)
        row=driver.run(steps=20,delay_us=1_000,checkpoint=checkpoint,checkpoint_steps=(4,))
        assert row['steps']==20 and row['simulation_s']==.04 and row['fault']==0
        assert len(checkpoints)==1 and [x['step_count'] for x in checkpoints]==[4]
        assert checkpoints[0]['sample_ns'] < original_deadline <= row['stamps'][-1,0]
        assert row['raw'].shape[0]==20 and row['stamps'].shape==(20,166)
        assert [int(x) for x in row['raw'][:,2]]==list(range(initial_revision+1,initial_revision+21))
        for index,checkpoint_row in zip((3,),checkpoints):
            assert checkpoint_row['revision']==int(row['raw'][index,2])
            assert checkpoint_row['sample_ns']==int(row['stamps'][index,1])
            assert np.array_equal(checkpoint_row['qpos'],row['raw'][index,73:73+plant.model.mj.nq])
        assert plant.revision-initial_revision==20
        assert abs(plant.data.time-initial_simulation-.04)<1e-10
    finally:
        driver.close()


def _capture_driver_run(driver):
    rows=[];run=driver.run
    def run_and_keep(**kwargs):
        row=run(**kwargs);rows.append(row);return row
    driver.run=run_and_keep
    return rows


def test_native_stop_atomic_remains_live_across_checkpoints(rig):
    rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right')
    driver=rt.native.driver;rows=_capture_driver_run(driver)
    rt.collision_monitor=ClearMonitor(rt,lambda d:d.signal(stop=True))
    metrics=rt.step(sink=lambda *args:None)
    assert metrics['native_rows']==20 and len(rows[-1]['stamps'])==20
    gate=next(e for e in reversed(rt.events) if e.get('kind')=='collision_gate')
    assert [c['step_count'] for c in gate['midcycle_checkpoints']]==[10]
    assert np.all(rows[-1]['stamps'][10:,4]==1)
    assert all(rt.body.mode(name)!='pursuit' for name in ('left','right'))


def test_partial_native_handoff_places_checkpoint_in_remaining_intervals(rig):
    rt,f=rig
    rt.collision_monitor=ClearMonitor(rt)
    rt._poll_collision(submit=True)
    metrics=rt._step_native(steps=5)
    gate=next(e for e in reversed(rt.events) if e.get('kind')=='collision_gate')
    assert metrics['native_rows']==5
    assert gate['final_revision']-gate['first_revision']==5
    assert [sample['step_count'] for sample in gate['midcycle_checkpoints']]==[2]
    assert all(sample['revision']<=gate['final_revision'] for sample in gate['midcycle_checkpoints'])


def test_release_generation_fence_stays_per_arm_across_checkpoints(rig):
    rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right')
    rows=_capture_driver_run(rt.native.driver)
    rt.collision_monitor=ClearMonitor(rt,lambda d:d.signal(mask=1))
    metrics=rt.step(sink=lambda *args:None)
    assert metrics['native_rows']==20 and len(rows[-1]['stamps'])==20
    left=[int(rows[-1]['stamps'][i,8]) for i in range(10,20)]
    right=[int(rows[-1]['stamps'][i,50]) for i in range(10,20)]
    assert all(mode!=1 for mode in left) and any(mode==1 for mode in right)
    assert rt.body.mode('left')!='pursuit' and rt.body.mode('right')=='pursuit'


def test_partial_native_fault_after_a_chunk_keeps_one_contiguous_prefix(rig):
    rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right')
    monitor=ClearMonitor(rt);rt.collision_monitor=monitor
    driver=rt.native.driver;plant=rt.plant;caps=driver.caps.copy()
    jerk=rt.body._refs['left'].profile.reference_jerk[0]
    caps[0,2]=jerk*.024**2/2+1e-8
    ids=np.array([*plant.body_qids,*plant.wheel_qids,*plant.body_dofs,*plant.wheel_dofs,
        *plant.body_actuators,*plant.wheel_actuators],np.int32)
    driver.lib.driver_destroy(driver.ctx)
    driver.ctx=None
    driver.ctx=driver.lib.driver_create(plant.model.mj._address,plant.data._address,ids.ctypes.data,caps.ctypes.data,200_000_000)
    assert driver.ctx
    geometry=np.array([*(site for side,site in plant.site_ids),plant.base_body_id],np.int32)
    driver.lib.driver_geometry(driver.ctx,geometry.ctypes.data)
    driver.lib.driver_sync(driver.ctx,driver.state.ctypes.data,plant.revision)
    driver.caps=caps;rows=[]
    metrics=rt.step(sink=lambda measured,verdict,br,wr:rows.append(measured.original.revision))
    assert 10<len(rows)<20,(len(rows),metrics,rt.faults)
    assert metrics['native_rows']==len(rows)
    assert metrics['final_revision']-metrics['first_revision']==len(rows)
    assert rows==list(range(metrics['first_revision']+1,metrics['final_revision']+1))
    assert any(x['reason']=='native_reference_point_rejected' for x in rt.faults)
