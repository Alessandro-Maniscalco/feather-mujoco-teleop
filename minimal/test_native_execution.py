"""Current behavior controls against the integrated native executor."""
from pathlib import Path
import os,time,json,runtime
C=Path(os.environ["TELEOP_MINIMAL_TEST_CANDIDATE"])
OUTPUT=Path(os.environ["NATIVE_TEST_OUTPUT"])
import pytest,numpy as np
from dataclasses import replace
from test_runtime import rig,target
import test_runtime as original
import test_rhoda_runtime as rhoda
from records import StreamMinimalPhysics
from teleop_v2.body_physics_record import dtype_for

def test_release(rig):original.test_release_brakes_only_its_arm_without_homing_or_disabling(rig)
def test_original_expiry(rig):original.test_original_expiry_is_never_renewed_by_reference_replacement(rig)
def test_neutral_controls(rig):original.test_direct_sticks_require_independent_current_neutral_without_click(rig)
def test_torso_neutral(rig):original.test_no_click_torso_actuates_then_neutral_and_expiry_brake_locally(rig)
def test_park_view_abort(rig):original.test_park_aborts_on_view_expiry_and_keeps_support(rig)
def test_stop_reset_enable(rig):original.test_b_reset_keeps_support_and_requires_release_then_fresh_y(rig)
def test_invalid_target_scope(rig):rhoda.test_invalid_new_target_holds_only_affected_arm_before_planning(rig)
def test_original_submitted_deadline(rig):rhoda.test_submitted_target_keeps_original_expiry_without_old_lag_certificate(rig)
def test_joint_guard(rig):rhoda.test_joint_guard_accepts_tuning_derivatives_but_rejects_actual_constraints(rig)
def test_useful_combined(rig,tmp_path):rhoda.test_bounded_continuous_targets_move_arms_head_base_and_torso(rig,tmp_path)

def test_current_records_originals(rig):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right')
 class Recorder:
  def __init__(self):self.rows=[]
  def stream(self,name,metadata):return name
  def offer(self,stream,data):self.rows.append((stream,data));return True
 recorder=Recorder();sink=StreamMinimalPhysics(rt,recorder);metrics=rt.step(sink=sink.record,health_ingress=lambda n:None)
 assert sink.count==20 and not sink.drops,sink.first_error
 raw=[d for key,d in recorder.rows if key=='complete-body-physics-substeps'];boundaries=np.array([np.frombuffer(d,dtype='<i8')for key,d in recorder.rows if key=='minimal-interval-boundaries'])
 assert boundaries.shape==(20,5)and np.all(np.diff(boundaries[:,4])>0)and np.all(boundaries[:,1]<boundaries[:,2])and np.all(boundaries[:,2]<boundaries[:,4]);assert np.all(boundaries[:,0]+1==boundaries[:,3])
 records=np.frombuffer(b''.join(raw),dtype=dtype_for(rt.model.mj.nq,rt.model.mj.nv,rt.model.mj.nu))
 assert records['times'][-1,2]==rt.last_observation.revision;assert not records['qpos'].flags.writeable
 np.savez_compressed(OUTPUT/'INTEGRATED_RECORD_ORIGINALS_V1.npz',records=records,boundaries=boundaries)
 (OUTPUT/'INTEGRATED_COST_V1.json').write_text(json.dumps(metrics,indent=2)+'\n')

def test_revoke_during_export_preserves_peer(rig,monkeypatch):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');native=rt.native;export=native.export;calls=[]
 def revoking(r,g):
  result=export(r,g)
  if g==0 and not calls:calls.append(True);native.driver.signal(1)
  return result
 monkeypatch.setattr(native,'export',revoking);rt.step()
 assert calls and rt.body.mode('left')!='pursuit'and rt.body.mode('right')=='pursuit'
 assert not rt.faults

def test_release_during_binding_preserves_peer(rig,monkeypatch):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');bind=rt._bind_interval;calls=[]
 def revoking(*args,**kwargs):
  result=bind(*args,**kwargs)
  if not calls:calls.append(True);assert f.state('release',False,'left').accepted
  return result
 monkeypatch.setattr(rt,'_bind_interval',revoking);rt.step()
 assert calls and rt.body.mode('left')!='pursuit'and rt.body.mode('right')=='pursuit'
 assert not rt.faults

def test_collision_coverage_expiry_latches(rig):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');rt.native.driver.set_collision_coverage(time.monotonic_ns()-1);rt.step()
 assert rt.collision_hold.reason=='collision_coverage_expired'and rt.plant.support_enabled
 assert not rt.faults and not rt.supervisor.operator_enabled
 rt.native.driver.set_collision_coverage(2**63-1);f.health();rt.step()
 assert rt.collision_hold.reason=='collision_coverage_expired'and not any(rt.body.mode(n)=='pursuit'for n in ('left','right'))


def test_y_park_completes_original_operation(rig):
 original.test_three_second_y_finishes_park_after_release_and_observes_motor_off(rig)

def test_fresh_regrab_binds_new_authority(rig):
 from teleop_v2.actions import DirectSelectionWitness
 rt,f=rig;f.acquire();old=target(rt,f,'left');rt.step();assert f.state('release',False,'left').accepted;rt.step();f.health()
 assert rt.body.mode('left')!='pursuit'
 assert not rt.supervisor.submit_intent(old,time.monotonic_ns())
 assert f.state('grip',True,'left').accepted;grip=f.states[('grip','left')];point=rt.last_observation.wrists['left'][0]
 ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=DirectSelectionWitness(grip[1],grip[2],tuple(point)));assert ack.accepted,ack
 new=target(rt,f,'left',offset=.05);assert new.stamp!=old.stamp;rt.step();assert rt.body.mode('left')=='pursuit'and not rt.faults

def test_partial_fault_keeps_originals(rig):
 import ctypes as ct
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');d=rt.native.driver;p=rt.plant
 # A private inconsistent driver cap injects a point fault after three valid
 # original intervals; the selected plant/model and commands remain untouched.
 caps=d.caps.copy();jerk=rt.body._refs['left'].profile.reference_jerk[0];caps[0,2]=jerk*.006**2/2+1e-8
 ids=np.array([*p.body_qids,*p.wheel_qids,*p.body_dofs,*p.wheel_dofs,*p.body_actuators,*p.wheel_actuators],np.int32)
 d.lib.driver_destroy(d.ctx);d.ctx=None;d.ctx=d.lib.driver_create(p.model.mj._address,p.data._address,ids.ctypes.data,caps.ctypes.data,200_000_000);assert d.ctx;geometry=np.array([*(site for side,site in p.site_ids),p.base_body_id],np.int32);d.lib.driver_geometry(d.ctx,geometry.ctypes.data);d.lib.driver_sync(d.ctx,d.state.ctypes.data,p.revision)
 rows=[];metric=rt.step(sink=lambda *args:rows.append(args));assert 0<len(rows)<20,(len(rows),metric,rt.faults)
 assert metric['final_revision']-metric['first_revision']==len(rows)
 assert any(x['reason']=='native_reference_point_rejected'for x in rt.faults)
 assert [r[0].original.revision for r in rows]==list(range(metric['first_revision']+1,metric['final_revision']+1))


def test_release_after_second_binding_preserves_peer(rig,monkeypatch):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');bind=rt._bind_interval;calls=[]
 def revoking(*args,**kwargs):
  result=bind(*args,**kwargs);calls.append(True)
  if len(calls)==2:assert f.state('release',False,'left').accepted
  return result
 monkeypatch.setattr(rt,'_bind_interval',revoking);rt.step()
 assert len(calls)==2 and rt.body.mode('left')!='pursuit'and rt.body.mode('right')=='pursuit'and not rt.faults


def test_feedback_loss_is_per_arm(rig):
 from teleop_v2.domain import SourceTime
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');rt.step();f.health();now=time.monotonic_ns();channel=rt.supervisor.channels['left'];old=channel.observation
 stale=SourceTime('local-monotonic',now-250_000_001,now-250_000_001,now+1_000_000_000)
 channel.observation=replace(old,field_times=(stale,)*3);generation=channel.generation;rt.step()
 assert rt.body.mode('left')!='pursuit'and rt.body.mode('right')=='pursuit'and channel.generation>generation
 assert not rt.faults

def test_artifact_paths_exist_before_enable():
 rt=runtime.MinimalRuntime(runtime.configuration(C),workers=False)
 try:
  assert not rt.plant.support_enabled and rt.native is not None and rt.native.driver.ctx
  assert len(rt.execution_artifacts)==5 and all(p.is_file()for p in rt.execution_artifacts)
 finally:rt.close()


def test_collision_hold_feedback_uses_the_existing_transport_state(rig):
 from types import SimpleNamespace as NS
 import sys
 sys.path.insert(0,str(C/"tools"))
 from browser_actions import BrowserActions
 from owner_heap import FrozenHistory
 from teleop_v2.operator_link import feedback
 from collision import CollisionResult
 rt,f=rig;rt._collision_hold(CollisionResult(False,'collision_coverage_stale','measured'),time.monotonic_ns())
 bridge=BrowserActions.__new__(BrowserActions);bridge.runtime=rt;bridge.closed=False;bridge._body_owner=True;bridge._reset_blockers=rt.reset_blocker_feedback is True;bridge.dispatcher=f.dispatch;values=[]
 bridge.rows=FrozenHistory(max_records=32,max_record_bytes=8192,max_total_bytes=262144,name='fixture-feedback');bridge.counts={'feedback_trace_failures':0}
 def offer(raw):values.append(feedback(raw))
 bridge.route=NS(transport=NS(offer_operator_feedback=offer));bridge.feedback()
 assert values[-1]['schema']=='operator-feedback-v3' and values[-1]['label']=='Holding'and not values[-1]['lifecycle']['operator_enabled']
 assert values[-1]['lifecycle']['phase']=='supported_hold'
 assert f.state('b',True).accepted;bridge.feedback()
 assert values[-1]['label']in('Stopping','Stopped')


def test_native_sync_uses_the_actual_python_transition_simulation_time(rig):
 rt,f=rig;f.health();driver=rt.native.driver
 # The passive-to-Enable boundary finishes its20 original Python intervals
 # after creating the native context. Synchronize its exact measured END.
 previous=rt.plant.data.time
 for _ in range(20):
  measured=rt.plant.advance_interval(rt.body.state,rt.body.state,rt.wheels.state,rt.wheels.state)
  rt.stats['substeps']+=1;rt._observe(measured.original)
 rt.guard._remember(measured)
 assert abs(rt.plant.data.time-previous-.04)<1e-10 and not rt.faults
 values=np.ascontiguousarray(np.concatenate((np.array([rt.body.state.position,rt.body.state.velocity,rt.body.state.acceleration]),np.array([rt.wheels.state.position,rt.wheels.state.velocity,rt.wheels.state.acceleration])),axis=1))
 driver.state=values;driver.lib.driver_sync(driver.ctx,values.ctypes.data,rt.plant.revision)
 f.health();rows=[];rt.step(sink=lambda o,v,*_:rows.append((o,v)))
 assert len(rows)==20 and all(v.accepted for _,v in rows),rt.faults
 assert all(abs(rows[i][0].original.simulation_time_s-rows[i-1][0].original.simulation_time_s-.002)<1e-10 for i in range(1,len(rows)))
 assert not rt.faults


def test_native_substep_originals_remain_readonly_after_buffer_reuse(rig,monkeypatch):
 """All 20 original rows survive output-buffer reuse and match stored records."""
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');f.health()
 class Recorder:
  def __init__(self):self.rows=[]
  def stream(self,name,metadata):return name
  def offer(self,name,data):self.rows.append((name,data));return True
 rec=Recorder();sink=StreamMinimalPhysics(rt,rec);seen=[];captured=[];run=rt.native.driver.run
 def recording_run(*args,**kwargs):
  row=run(*args,**kwargs);captured.append(row);return row
 def recording_sink(measured,verdict,body,wheels):
  seen.append((measured,body,wheels));return sink.record(measured,verdict,body,wheels)
 monkeypatch.setattr(rt.native.driver,'run',recording_run)
 metrics=rt.step(sink=recording_sink,health_ingress=lambda n:None)
 assert metrics['native_rows']==len(seen)==20 and sink.receipt()['complete']
 original=captured[0]['raw'].copy();stamps=captured[0]['stamps'].copy();model=rt.plant.model.mj
 frames=np.frombuffer(b''.join(data for name,data in rec.rows if name=='complete-body-physics-substeps'),dtype=dtype_for(model.nq,model.nv,model.nu))
 boundaries=np.array([np.frombuffer(data,dtype='<i8')for name,data in rec.rows if name=='minimal-interval-boundaries'])
 assert len(frames)==len(boundaries)==20
 assert np.array_equal(frames['qpos'],original[:,73:73+model.nq])
 assert np.array_equal(frames['qvel'],original[:,73+model.nq:73+model.nq+model.nv])
 assert np.array_equal(frames['qacc'],original[:,73+model.nq+model.nv:73+model.nq+2*model.nv])
 assert np.array_equal(frames['body_reference'],original[:,4:73].reshape(20,3,23)[:,:,:20])
 assert np.array_equal(frames['wheel_reference'],original[:,4:73].reshape(20,3,23)[:,:,20:])
 assert np.array_equal(boundaries[:,2],stamps[:,0]) and np.array_equal(boundaries[:,4],stamps[:,1])
 snapshots=[(m.original.qpos.copy(),m.original.qvel.copy(),b.position.copy(),w.position.copy())for m,b,w in seen]
 for m,b,w in seen:
  for arr in (m.original.qpos,m.original.qvel,b.position,w.position):assert not arr.flags.writeable
 with pytest.raises(ValueError):seen[0][0].original.qpos[0]=123.
 captured[0]['raw'][:]=float('nan')
 for (m,b,w),saved in zip(seen,snapshots):
  assert all(np.array_equal(actual,expected) for actual,expected in zip((m.original.qpos,m.original.qvel,b.position,w.position),saved))
