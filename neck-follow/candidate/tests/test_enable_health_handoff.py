"""Production Enable handoff from archived wire/clock; no plant/owner construction."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import json
import pytest
from teleop_v2.actions import (ActionDispatcher,ENABLE_HEALTH_POLICY,ENABLE_HEALTH_HANDOFF_NS,
    ENABLE_HEALTH_STREAMS,WireAction,WirePresentation,DirectSelectionWitness,encode_action,decode_action)
from teleop_v2.body_inputs import BodyControls
from teleop_v2.domain import Supervisor,SourceTime,Observation,PresentedFrame,FrameReference,INPUT_LIFETIME_NS
from teleop_v2.transport import ClockProof
F=Path(__file__).parent/'fixtures/v3-enable-health-handoff.json'
ROOT=Path(__file__).resolve().parents[1]
CLOUD=ROOT/'profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json'

class Replay:
 def __init__(self,selected=True,initial_alignment_policy=None):
  try:self.fixture=json.loads(F.read_text())
  except FileNotFoundError:pytest.skip('private historical Enable-handoff fixture not supplied')
  self.proofs=self.fixture['proofs'];self.acks=[]
  self.groups=self.fixture['groups'];self.rows=[r for g in self.groups for r in g['actions']]
  self.y=next(r for r in self.rows if r['ack']['reason']=='enable_acknowledged');w=decode_action(bytes.fromhex(self.y['raw_hex']));self.w=w
  self.now=self.proofs[1]['proof']['established_ns'];captures={}
  self.s=Supervisor(robot_id=w.robot_id,config_hash=w.stamp.config_hash,model_hash=w.stamp.model_hash,source_clock_epoch=w.clock_epoch,plant_clock_epoch='virtual-plant',resolve_capture=captures.get,require_enable=True,initial_alignment_policy=initial_alignment_policy)
  assert self.s.connect(w.participant_id,w.stamp.session_epoch,self.now,authenticated=True)
  for side in self.s.channels:
   st=SourceTime('virtual-plant',self.now,self.now,self.now+1000000000)
   assert self.s.observe(Observation(side,1,(st,)*3,(0.,0.),(0.,0.),(0.,0.)),self.now)
   assert self.s.mark_rest(side,1,self.now,braking_reference_complete=True)
  self.ref=FrameReference('virtual-camera',1,'virtual-profile');captures[self.ref]=st
  assert self.s.present(PresentedFrame(self.ref,self.now,self.now+1000000000),w.participant_id,w.stamp.session_epoch,self.now)
  self.d=ActionDispatcher(self.s,select=lambda*a:None,operation_handler=self.operation,
   physical_continuity_policy='same_grab_edge_v2',state_witness_policy='pose_true_edge_generations_v2',
   ingress_policy='complete_owned_ingress_before_expiry_v1',handoff_witness_policy='overlapping_original_true_edges_v1',
   enable_health_continuity_policy=ENABLE_HEALTH_POLICY if selected else None)
  for g in self.groups:
   if min(decode_action(bytes.fromhex(r['raw_hex'])).sequence for r in g['actions'])>17:break
   with self.d.ingress_batch(lambda:g['batch']['finished_ns']):
    for r in g['actions']:
     a=decode_action(bytes.fromhex(r['raw_hex']))
     if a.sequence<=17:
      ack=self.send(a,r['received_ns'],batch=False);assert ack.accepted,(a,ack)
   self.now=g['batch']['finished_ns']
  assert self.s.operator_enabled and not self.s.calibrated
  self.old={k:self.d._leases[k]for k in ENABLE_HEALTH_STREAMS}
 def operation(self,request,now):
  if request.kind=='enable':return self.s.enable_operation(self.w.participant_id,self.w.stamp.session_epoch,now,support_enabled=True)
  return self.s.disable_operation(self.w.participant_id,self.w.stamp.session_epoch,now)
 def proof(self,now):return ClockProof(**max((p for p in self.proofs if p['received_ns']<=now),key=lambda p:p['received_ns'])['proof'])
 def send(self,a,now=None,*,batch=True,sender=None,clock=None):
  now=self.now if now is None else now
  if batch:
   with self.d.ingress_batch(lambda:now):return self.send(a,now,batch=False,sender=sender,clock=clock)
  ack=self.d.dispatch(encode_action(a),now,authenticated_participant=sender or self.w.participant_id,proof=clock or self.proof(now));self.now=now;return ack
 def next(self,stream='tracking:left',seq=18):
  return next((r,decode_action(bytes.fromhex(r['raw_hex'])))for r in self.rows if (lambda a:a.action_type+':'+a.channel==stream and a.sequence==seq)(decode_action(bytes.fromhex(r['raw_hex']))))
 def after_enable(self):
  for g in self.groups:
   rows=[r for r in g['actions']if decode_action(bytes.fromhex(r['raw_hex'])).sequence>=18 and decode_action(bytes.fromhex(r['raw_hex'])).action_type in('focus','tracking')]
   if not rows:continue
   with self.d.ingress_batch(lambda:g['batch']['finished_ns']):
    for r in rows:
     a=decode_action(bytes.fromhex(r['raw_hex']));self.acks.append((r,self.send(a,r['received_ns'],batch=False)))
   self.now=g['batch']['finished_ns']
 def no_motion(self):
  assert not self.s.calibrated
  assert all(not c.grabbed and c.latest is None and c.anchor is None for c in self.s.channels.values())

@pytest.mark.parametrize('selected',[False,True])
def test_exact_v3_enable_and_24_inflight_true_observations(selected):
 r=Replay(selected);r.after_enable();assert len(r.acks)==24
 assert all(ack.accepted is selected for _,ack in r.acks)
 assert all(ack.reason==('enable_health_continuity'if selected else'action_generation')for _,ack in r.acks)
 r.no_motion()
 if selected:
  for row,ack in r.acks:
   a=decode_action(bytes.fromhex(row['raw_hex']));assert a.stamp.calibration_revision==0 and ack.stamp.calibration_revision==1
  assert r.d._enable_health_handoff[0]==r.proof(r.y['received_ns']).map(r.w.source_time_ns,r.y['received_ns']).earliest_ns+500000000
 else:assert not all(c.tracked for c in r.s.channels.values())

def test_exact_tracking20_uses_overlap_only_inside_complete_handoff():
 r=Replay();r.after_enable();row,ack=next((x,a)for x,a in r.acks if decode_action(bytes.fromhex(x['raw_hex'])).action_type=='tracking'and decode_action(bytes.fromhex(x['raw_hex'])).channel=='left'and decode_action(bytes.fromhex(x['raw_hex'])).sequence==20)
 previous=next(x for x in r.rows if (lambda w:w.action_type=='tracking'and w.channel=='left'and w.sequence==19)(decode_action(bytes.fromhex(x['raw_hex']))))
 old=decode_action(bytes.fromhex(previous['raw_hex']));src=r.proof(previous['received_ns']).map(old.source_time_ns,previous['received_ns']);assert row['received_ns']-(src.earliest_ns+200000000)==5496617;assert ack.accepted

@pytest.mark.parametrize('fault',['session','config','model','scene','stop','calibration','grab','sender','clock','edge','edge_time','old_source','future_source','reordered','prior_tick','outside_batch','focus_loss','tracking_loss','transient_focus','transient_health','transient_clock','transient_grip','owner_stop','reset','revision','alignment','operation','current_takeover'])
def test_loss_identity_order_and_takeover_fences_cannot_reopen(fault):
 r=Replay();row,a=r.next();now=row['received_ns'];kwargs={};fields=dict(session='session_epoch',config='config_hash',model='model_hash',scene='scene_revision',stop='stop_generation',calibration='calibration_revision',grab='grab_generation')
 if fault in fields:
  field=fields[fault];v=getattr(a.stamp,field);a=replace(a,stamp=replace(a.stamp,**{field:v+'-wrong'if isinstance(v,str)else v+2}))
 elif fault=='sender':kwargs['sender']='other'
 elif fault=='clock':a=replace(a,clock_epoch='other')
 elif fault=='edge':a=replace(a,edge_generation=a.edge_generation+2,edge_source_ns=a.source_time_ns)
 elif fault=='edge_time':a=replace(a,edge_source_ns=a.edge_source_ns+1)
 elif fault=='old_source':a=replace(a,source_time_ns=a.source_time_ns-200000000)
 elif fault=='future_source':a=replace(a,source_time_ns=a.source_time_ns+300000000)
 elif fault=='reordered':a=replace(a,sequence=16)
 elif fault=='prior_tick':now=r.old['tracking:left'].source.earliest_ns+200000000;r.d.tick(now)
 elif fault=='outside_batch':kwargs['batch']=False
 elif fault in('focus_loss','tracking_loss'):
  kind,side=('focus','global')if fault=='focus_loss'else('tracking','left');lease=r.old[kind+':'+side];loss=WireAction(kind,'loss',r.w.robot_id,r.w.participant_id,side,lease.stamp,18,a.source_time_ns,a.clock_epoch,False,lease.edge_generation+1,a.source_time_ns);assert r.send(loss,now).accepted
  a=replace(a,sequence=19,source_time_ns=a.source_time_ns+1)
 elif fault.startswith('transient_'):
  name=fault[10:]
  if name=='grip':assert r.s.grip('left',True,r.w.participant_id,r.w.stamp.session_epoch,now);assert r.s.grip('left',False,r.w.participant_id,r.w.stamp.session_epoch,now)
  else:
   key={'focus':'focused','health':'healthy','clock':'clock_valid'}[name];r.s.set_health(now,**{key:False});r.s.set_health(now,**{key:True})
 elif fault=='owner_stop':assert r.s.stop('stop',r.w.participant_id,r.w.stamp.session_epoch,now)
 elif fault=='reset':r.s._reset_serial+=1
 elif fault=='revision':r.s.revise(now,scene_revision=1)
 elif fault=='alignment':r.s.calibrated=True
 elif fault=='operation':assert r.s.disable_operation(r.w.participant_id,r.w.stamp.session_epoch,now)
 elif fault=='current_takeover':
  current=replace(a,stamp=r.s.stamp('left'));assert r.send(current,now).accepted;row,a=r.next('tracking:right');now=row['received_ns']
 before=r.d._leases['tracking:left'].source;ack=r.send(a,now,**kwargs);assert ack is None or not ack.accepted,(fault,ack)
 assert r.d._leases['tracking:left'].source==before
 # A subsequent otherwise valid old-identity packet still cannot reopen a loss.
 if fault in('prior_tick','focus_loss','tracking_loss','transient_focus','transient_health','transient_clock','transient_grip','owner_stop','reset','revision','alignment','operation','current_takeover','edge'):
  assert r.d._enable_health_handoff is None


def test_takeover_of_one_stream_closes_all_old_identity_handoff():
 r=Replay();row,a=r.next();assert r.send(replace(a,stamp=r.s.stamp('left')),row['received_ns']).accepted
 assert r.d._enable_health_handoff is None
 row,a=r.next('focus:global');assert not r.send(a,row['received_ns']).accepted


def test_each_renewed_health_observation_still_expires_at_original_200ms():
 r=Replay();row,a=r.next();assert r.send(a,row['received_ns']).accepted;source=r.d._leases['tracking:left'].source;expiry=source.earliest_ns+INPUT_LIFETIME_NS
 r.d.tick(expiry-1);assert r.s.channels['left'].tracked;r.d.tick(expiry);assert not r.s.channels['left'].tracked and r.d._enable_health_handoff is None


def test_fixed500ms_from_enable_original_is_not_renewed():
 r=Replay();deadline=r.d._enable_health_handoff[0];r.after_enable();assert r.d._enable_health_handoff[0]==deadline
 # Keep all three sources genuinely fresh near the fixed handoff boundary.
 def renew(now,source_ns,sequence):
  result=[]
  with r.d.ingress_batch(lambda:now):
   for stream in ENABLE_HEALTH_STREAMS:
    _,a=r.next(stream);result.append(r.send(replace(a,source_time_ns=source_ns,sequence=sequence,action_id=stream+str(sequence)),now,batch=False))
  return result
 assert all(a.accepted for a in renew(deadline-30000000,2065300000,100))
 assert all(a.accepted for a in renew(deadline-1,2080000000,101))
 assert r.d._enable_health_handoff[0]==deadline
 assert all(not a.accepted for a in renew(deadline,2080000001,102))
 assert r.d._enable_health_handoff is None

@pytest.mark.parametrize('kind',['grip','begin_grab','calibrate','y','presentation','head','body'])
def test_old_identity_never_bridges_motion_alignment_or_other_actions(kind):
 r=Replay();row,health=r.next();now=row['received_ns'];side='left'if kind in('grip','begin_grab')else'global';stamp=r.old['tracking:left'].stamp if side=='left'else r.old['focus:global'].stamp
 kw={}
 if kind in('grip','y'):kw=dict(pressed=True,edge_generation=1,edge_source_ns=health.source_time_ns)
 if kind in('begin_grab','presentation','head','body'):kw['presented_frame']=WirePresentation(r.ref,health.source_time_ns,health.source_time_ns+100000000)
 if kind=='begin_grab':kw['selection']=DirectSelectionWitness(1,health.source_time_ns,(0.,0.,0.))
 if kind=='head':kw['head_orientation']=(0.,0.,0.,1.)
 if kind=='body':kw['body_controls']=BodyControls((0.,1.),(0.,-1.),False,False)
 a=WireAction(kind,'other-'+kind,r.w.robot_id,r.w.participant_id,side,stamp,18,health.source_time_ns,health.clock_epoch,**kw)
 ack=r.send(a,now);assert ack is not None and not ack.accepted;assert ack.reason in('action_generation','edge_conflict');r.no_motion()


def test_duplicate_receipt_cannot_extend_source_or_handoff_deadline():
 r=Replay();row,a=r.next();ack=r.send(a,row['received_ns']);source=r.d._leases['tracking:left'].source;deadline=r.d._enable_health_handoff[0];assert r.send(a,row['received_ns'])==ack;assert r.d._leases['tracking:left'].source is source and r.d._enable_health_handoff[0]==deadline


def test_selected_profile_and_active_minimal_dispatcher_without_construction(monkeypatch):
 import importlib.util,sys
 from teleop_v2.model import SimulationProfile
 minimal=next(parent/'minimal' for parent in ROOT.parents if (parent/'minimal/runtime.py').is_file())
 monkeypatch.syspath_prepend(str(minimal))
 spec=importlib.util.spec_from_file_location('enable_handoff_active_minimal_runtime',minimal/'runtime.py')
 module=importlib.util.module_from_spec(spec);monkeypatch.setitem(sys.modules,spec.name,module);spec.loader.exec_module(module)
 MinimalRuntime=module.MinimalRuntime
 assert MinimalRuntime.__bases__==(object,)  # The active owner does not inherit BodyRuntime.
 def forbidden(*args,**kwargs):raise AssertionError('runtime constructor/native prepare must not run')
 monkeypatch.setattr(MinimalRuntime,'__init__',forbidden)
 monkeypatch.setattr(module,'prepare_native_execution',forbidden)
 p=SimulationProfile.load(CLOUD);assert p.raw['enable_health_continuity_policy']==ENABLE_HEALTH_POLICY
 r=Replay(False);runtime=MinimalRuntime.__new__(MinimalRuntime);runtime.actions=None;runtime.supervisor=r.s;runtime.profile=p;runtime.head=NS(accept=lambda*a:None)
 d=runtime.dispatcher(lambda*a:None);assert d.enable_health_continuity_policy==ENABLE_HEALTH_POLICY
 assert d.operation_handler.__self__ is runtime and d.operation_handler.__func__ is MinimalRuntime.request_operation
 assert p.raw['operator_state_heartbeat_ns']==25000000 and INPUT_LIFETIME_NS==200000000 and ENABLE_HEALTH_HANDOFF_NS==500000000
 assert p.raw['max_feedback_age_s']==.25 and p.raw['operator_stream_startup_timeout_ms']==350

@pytest.mark.parametrize('field,value',[('enable_health_continuity_policy',None),('enable_health_continuity_policy',True),('enable_health_continuity_policy','unknown'),('operator_handoff_witness_policy',None),('operator_ingress_policy',None),('operator_state_witness_policy',None)])
def test_policy_requires_explicit_exact_selected_dependencies(tmp_path,field,value):
 from teleop_v2.model import SimulationProfile
 raw=json.loads(CLOUD.read_text());raw[field]=value;p=tmp_path/'bad.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)


def test_legacy_profiles_and_constructor_default_remain_strict():
 from teleop_v2.model import SimulationProfile
 p=CLOUD.with_name('normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json');assert 'enable_health_continuity_policy'not in SimulationProfile.load(p).raw
 r=Replay(False);assert r.d._enable_health_handoff is None
 with pytest.raises(ValueError,match='enable_health_continuity'):ActionDispatcher(r.s,select=lambda*a:None,enable_health_continuity_policy=ENABLE_HEALTH_POLICY)


@pytest.mark.parametrize('overlap_ns,accepted',[(1,True),(0,False),(-1,False)])
def test_conservative_original_overlap_boundary_is_exact(overlap_ns,accepted):
 r=Replay();row,a=r.next();now=row['received_ns'];source=r.proof(now).map(a.source_time_ns,now);old=r.d._leases['tracking:left'];at=source.latest_ns-INPUT_LIFETIME_NS+overlap_ns
 r.d._leases['tracking:left']=replace(old,source=replace(old.source,earliest_ns=at,latest_ns=at))
 assert now-at>=INPUT_LIFETIME_NS
 ack=r.send(a,now);assert ack.accepted is accepted
 assert ack.reason==('enable_health_continuity'if accepted else'action_generation')

@pytest.mark.parametrize('fault',['prior_proof','current_proof','coalesced_grip','source_clock_revision','reconnect'])
def test_additional_original_proof_and_authority_fences(fault):
 r=Replay();row,a=r.next();now=row['received_ns'];kwargs={}
 if fault=='prior_proof':
  x=r.d._leases['tracking:left'];r.d._leases['tracking:left']=replace(x,source=replace(x.source,proof_expires_ns=0))
 elif fault=='current_proof':kwargs['clock']=replace(r.proof(now),expires_ns=now-1)
 elif fault=='coalesced_grip':
  x=r.d._cursors['grip:left'];r.d._cursors['grip:left']=replace(x,pressed=True,edge_generation=x.edge_generation+1)
 elif fault=='source_clock_revision':r.s.revise(now,source_clock_epoch='new-clock')
 else:
  assert r.s.disconnect(r.w.stamp.session_epoch,now);assert r.s.connect(r.w.participant_id,'new-session',now,authenticated=True)
 before=r.d._leases['tracking:left'].source;ack=r.send(a,now,**kwargs);assert ack is None or not ack.accepted
 if fault not in('reconnect','source_clock_revision'):assert r.d._leases['tracking:left'].source==before
 else:assert not r.d._leases and r.d._enable_health_handoff is None


def test_periodic_healthy_observations_do_not_create_a_false_loss_revision():
 r=Replay();revision=r.s.input_loss_revision;row,a=r.next();now=row['received_ns']
 r.s.set_health(now,healthy=True,focused=True,clock_valid=True)
 assert r.s.input_loss_revision==revision and r.send(a,now).accepted

