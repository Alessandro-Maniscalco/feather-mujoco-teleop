"""Exact Disable health-stamp bridge; virtual wire clocks, no timing qualification."""
from dataclasses import replace
from pathlib import Path
import hashlib,json
import pytest
from teleop_v2.model import SimulationProfile,PROJECT
from test_body_runtime import configuration,inputs,OwnerRig
KEY='park_health_continuity_policy'
POLICY='captured_true_edges_original_200ms_v1'
STREAMS=('focus:global','tracking:left','tracking:right')
def rig_for(configuration,tmp_path,selected):
 raw=json.loads(Path(configuration.files[0][0]).read_text())
 if selected:raw[KEY]=POLICY
 path=tmp_path/'park-health.json';path.write_text(json.dumps(raw))
 cfg=replace(configuration,files=((str(path),hashlib.sha256(path.read_bytes()).hexdigest()),*configuration.files[1:]))
 rig=OwnerRig(cfg);rig.enable();rig.disable()
 old={n:rig.dispatcher._leases[n]for n in STREAMS}
 assert rig.runtime.operations.parking and all(x.stamp.calibration_revision+1==rig.s.calibration_revision for x in old.values())
 return rig,old
def old_true(rig,old,stream,**changes):
 kind,channel=stream.split(':');prior=old[stream]
 a=rig.action(kind,channel,pressed=True,edge_generation=prior.edge_generation,edge_source_ns=prior.edge_source_ns)
 return replace(a,stamp=prior.stamp,**changes)
@pytest.mark.parametrize('selected',[False,True])
def test_reproduced505_disable_stamp_gap_keeps_only_live_existing_health(configuration,tmp_path,selected):
 r,old=rig_for(configuration,tmp_path,selected)
 try:
  operation=r.runtime.operations.operation;origin=r.now;original_deadline=operation.deadline_ns
  for i in range(1,8):
   r.refresh(origin+i*40_000_000)
   for stream in STREAMS:
    a=old_true(r,old,stream);ack=r.send(a)
    assert ack.accepted is selected,(i,stream,ack.reason)
    if selected:
     assert ack.reason=='park_health_continuity'
     lease=r.dispatcher._leases[stream]
     assert lease.source.original==a.source_time_ns and lease.stamp==ack.stamp
   r.runtime._enforce(r.now)
   if not selected and not r.runtime.operations.parking:break
  assert r.runtime.operations.parking is selected
  assert r.runtime.operations.operation is operation and operation.deadline_ns==original_deadline
  assert not r.s.operator_enabled and r.runtime.plant.support_enabled
  records=[x for x in r.runtime.events if x['kind']=='body_park_health_continuity']
  if selected:
   assert len(records)==21
   assert all(x['original_stamp'].calibration_revision+1==x['internal_lease_stamp'].calibration_revision for x in records)
   assert all(x['operation_generation']==r.runtime.operations.generation and x['operation_deadline_ns']==original_deadline for x in records)
  else:assert not records and r.runtime.operations.reason=='park_authority_or_health_lost'
 finally:r.close()
@pytest.mark.parametrize('mutation',['config','model','scene','stop','calibration','grab','edge','edge_time','expired_source','future_source','expired_lease','focus_removed','tracking_removed','stop_action','operation_replaced','operation_aborted'])
def test_bridge_cannot_revive_or_cross_other_fences(configuration,tmp_path,mutation):
 r,old=rig_for(configuration,tmp_path,True)
 try:
  r.refresh(r.now+40_000_000);a=old_true(r,old,'tracking:left')
  stamp_fields=dict(config='config_hash',model='model_hash',scene='scene_revision',stop='stop_generation',calibration='calibration_revision',grab='grab_generation')
  if mutation in stamp_fields:
   field=stamp_fields[mutation];value=getattr(a.stamp,field)
   a=replace(a,stamp=replace(a.stamp,**{field:value+'wrong'if isinstance(value,str)else value+2}))
  elif mutation=='edge':a=replace(a,edge_generation=a.edge_generation+1)
  elif mutation=='edge_time':a=replace(a,edge_source_ns=a.edge_source_ns+1)
  elif mutation=='expired_source':a=replace(a,source_time_ns=r.now-200_000_000)
  elif mutation=='future_source':a=replace(a,source_time_ns=r.now+1)
  elif mutation=='expired_lease':
   r.refresh(r.now+201_000_000);a=replace(a,source_time_ns=r.now)
  elif mutation in('focus_removed','tracking_removed'):
   stream='focus:global'if mutation=='focus_removed'else'tracking:left';kind,channel=stream.split(':');lease=old[stream]
   removal=r.action(kind,channel,pressed=False,edge_generation=lease.edge_generation+1,edge_source_ns=r.now)
   assert r.send(replace(removal,stamp=lease.stamp)).accepted
  elif mutation=='stop_action':assert r.send(r.action('stop')).accepted
  elif mutation=='operation_replaced':r.runtime.operations.operation=replace(r.runtime.operations.operation)
  else:r.runtime.operations.abort('explicit_test_abort',r.now)
  lease=r.dispatcher._leases['tracking:left'];before=lease.source.original
  ack=r.send(a);assert ack is not None and not ack.accepted
  assert r.dispatcher._leases['tracking:left'].source.original==before
  assert not r.s.operator_enabled
 finally:r.close()
def test_even_owned_batch_cannot_restore_an_expired_old_health_edge(configuration,tmp_path):
 r,old=rig_for(configuration,tmp_path,True)
 try:
  r.refresh(r.now+201_000_000);d=r.dispatcher;d._ingress_batch_active=True;d._ingress_batch_count=0
  assert not r.send(old_true(r,old,'focus:global')).accepted
  d._ingress_batch_active=False;r.runtime._enforce(r.now)
  assert r.runtime.operations.phase=='supported_hold'and not r.s.focused
 finally:r.close()
@pytest.mark.parametrize('value',[None,True,40,'unknown'])
def test_policy_selection_is_explicit_and_exact(tmp_path,value):
 raw=json.loads((PROJECT/'profiles/normal-teleop-owner40-reserve80-longpoll-v1-prospective.json').read_text());raw[KEY]=value
 path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='park_health_continuity'):SimulationProfile.load(path)
