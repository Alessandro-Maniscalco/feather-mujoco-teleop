"""Selected Disable-Y continuity, original wire replay and real operation consumer.

Feedback/video/support are virtual. No plant/native owner is constructed and no
historical course is regraded. Synthetic later held acquisitions are labelled.
"""
from dataclasses import asdict,replace
from pathlib import Path
from types import SimpleNamespace as NS
import json
import pytest
from teleop_v2.actions import ActionDispatcher,decode_action,encode_action,parse_action
from teleop_v2.domain import Supervisor,SourceTime,Observation,FrameReference,PresentedFrame,INPUT_LIFETIME_NS
from teleop_v2.transport import ClockProof
from teleop_v2.y_gesture import EnableDisableRequest,OWNED_DISABLE_HOLD_POLICY,COMPLETED_RELEASE_POLICY
from teleop_v2.model import SimulationProfile
from test_completed_y_release import stationary_operations,active_module,real_operation_rig,CLOUD
F=json.loads((Path(__file__).parent/'fixtures/v13-y-hold.json').read_text())

def exact_rig(monkeypatch,selected=True):
 m=active_module(monkeypatch);groups=F['groups'];rows=[r for g in groups for r in g['rows']]
 first=decode_action(bytes.fromhex(rows[0]['raw_hex']));begin=min(g['batch']['started_ns']for g in groups)-1_000_000;captures={}
 s=Supervisor(robot_id=first.robot_id,config_hash=first.stamp.config_hash,model_hash=first.stamp.model_hash,source_clock_epoch=first.clock_epoch,plant_clock_epoch='virtual',resolve_capture=captures.get,require_enable=True,initial_alignment_policy='enable_reserved_revision_exact500ms_v1')
 assert s.connect(first.participant_id,first.stamp.session_epoch,begin,authenticated=True)
 sequence=0
 def feedback(now):
  nonlocal sequence
  sequence+=1;source=SourceTime('virtual',now,now,now+1_000_000_000)
  for side in s.channels:
   assert s.observe(Observation(side,sequence,(source,)*3,(0.,0.),(0.,0.),(0.,0.)),now)
   assert s.mark_rest(side,sequence,now,braking_reference_complete=True)
  ref=FrameReference('virtual',sequence,'virtual');captures[ref]=source
  assert s.present(PresentedFrame(ref,now,now+1_000_000_000),s.owner,s.session_epoch,now)
 for side in s.channels:s.set_tracking(side,True,begin);s.grip(side,False,s.owner,s.session_epoch,begin)
 feedback(begin);s.set_health(begin,sticks_neutral=True);operations,_=stationary_operations(s)
 assert operations.request(EnableDisableRequest('enable',1,0,0,begin,operations.context()),begin,eligible=True,continuity=(0,0,0))
 assert s.calibrate(s.owner,s.session_epoch,begin)
 for side,generation in zip(s.channels,rows[0]['ack']['grab_generations']):s.channels[side].generation=generation
 raw=dict(SimulationProfile.load(CLOUD).raw)
 if not selected:raw.pop('y_hold_policy')
 r=m.MinimalRuntime.__new__(m.MinimalRuntime);r.actions=None;r.supervisor=s;r.profile=NS(raw=raw);r.head=NS(accept=lambda*a:False);r.collision_recovery=False;r.collision_hold=None;r.plant=operations.plant
 d=r.dispatcher(lambda*a:None);requests=[]
 def deliver(req,now):
  assert len(req.context)==7 and req.context==operations.context()
  requests.append(req)
  return operations.request(req,now,eligible=d._operation_eligible(now),continuity=tuple(d._cursors[k].edge_generation for k in('focus:global','tracking:left','tracking:right')))
 d.operation_handler=deliver
 return NS(d=d,s=s,runtime=r,operations=operations,requests=requests,feedback=feedback)

def cp(now):return ClockProof(**max((p for p in F['proofs']if p['received_ns']<=now),key=lambda p:p['received_ns'])['proof'])

def replay(r,*,stop_before_release=False):
 replies=[];gaps=[];last_held=None
 for group in F['groups']:
  with r.d.ingress_batch(lambda:group['batch']['finished_ns']):
   for row in group['rows']:
    a=decode_action(bytes.fromhex(row['raw_hex']));now=row['received_ns']
    if stop_before_release and a.action_type=='y' and not a.pressed and last_held is not None:
     return replies,gaps,last_held
    r.feedback(now)
    ack=r.d.dispatch_parsed(parse_action(bytes.fromhex(row['raw_hex'])),now,authenticated_participant=r.s.owner,proof=cp(now),owned_received_ns=row['native_received_ns'])
    assert ack is not None and ack.reason==row['ack']['reason'] and ack.accepted==row['ack']['accepted']
    replies.append(ack)
    if a.action_type=='y' and a.pressed:last_held=row
    if r.d.y_hold_continuity is not None:gaps.append(dict(r.d.y_hold_continuity,mode=r.d.y_gesture.mode,sequence=a.sequence))
 return replies,gaps,last_held

@pytest.mark.parametrize('selected',[False,True])
def test_exact672_original_outcomes_and_original_hold_shortfall(monkeypatch,selected):
 r=exact_rig(monkeypatch,selected);replies,gaps,last=replay(r)
 assert len(replies)==672 and not r.requests and r.operations.phase=='enabled'
 assert r.s.operator_enabled and r.d.y_gesture.mode is None
 a=decode_action(bytes.fromhex(last['raw_hex']));proof=cp(last['received_ns'])
 assert proof.map(a.source_time_ns,last['received_ns']).earliest_ns-proof.map(a.edge_source_ns,last['received_ns']).latest_ns==2_979_056_890
 if selected:
  assert [g['sequence']for g in gaps]==[1026,1065,1083]
  assert all(g['reason']=='continued' and g['mode']=='disable_hold' and g['native_received_ns']<g['prior_deadline_ns']for g in gaps)
 else:assert gaps==[]

@pytest.mark.parametrize('selected',[False,True])
def test_synthetic_later_genuine_held_acquisition_required_for_real_park(monkeypatch,selected):
 r=exact_rig(monkeypatch,selected);replies,gaps,last=replay(r,stop_before_release=True)
 assert not r.requests and r.operations.phase=='enabled'
 ack,current,proof,now=continue_held(r,last)
 assert ack.reason==('disable_requested'if selected else'y_enabled')
 assert r.operations.parking is selected and len(r.requests)==int(selected)
 if selected:
  assert not r.s.operator_enabled and r.operations.plant.support_enabled
  assert r.operations.operation.deadline_ns-now==20_000_000_000
  assert r.operations.operation.request.source_original_ns==current.source_time_ns
  assert proof.map(current.source_time_ns,now).earliest_ns-proof.map(current.edge_source_ns,now).latest_ns>=3_000_000_000


def continue_held(r,last):
 a=decode_action(bytes.fromhex(last['raw_hex']));now=last['received_ns']+50_000_000
 # A new fixture acquisition, beyond all recorded held samples. Old originals
 # and the release in the exact672 branch remain untouched.
 current=replace(a,sequence=a.sequence+1,action_id='synthetic-later-held',source_time_ns=a.source_time_ns+50_000_000)
 r.feedback(now)
 with r.d.ingress_batch(lambda:now):
  proof=cp(now)
  for key in ('focus:global','tracking:left','tracking:right'):
   cursor=r.d._leases[key];kind,channel=key.split(':')
   health=replace(current,action_type=kind,channel=channel,sequence=cursor.sequence+1,action_id='synthetic-'+key,pressed=True,edge_generation=cursor.edge_generation,edge_source_ns=cursor.edge_source_ns,stamp=cursor.stamp)
   assert r.d.dispatch_parsed(parse_action(encode_action(health)),now,authenticated_participant=r.s.owner,proof=proof,owned_received_ns=now).accepted
  ack=r.d.dispatch_parsed(parse_action(encode_action(current)),now,authenticated_participant=r.s.owner,proof=proof,owned_received_ns=now)
 return ack,current,proof,now


def gap_rig():
 r,ops,requests,support=real_operation_rig();r.dispatcher.y_hold_policy=OWNED_DISABLE_HOLD_POLICY
 r.pulse(True);r.pulse(False);r.pulse(True)
 d=r.dispatcher;old=d._leases['y:global'];deadline=old.source.earliest_ns+INPUT_LIFETIME_NS
 r.refresh(deadline+1);r.rest()
 return r,old,deadline

def send_gap(r,old,deadline,*,native="default",changes=None,proof=None,participant='operator',batch=True):
 d=r.dispatcher
 action=r.action('y',pressed=True,edge_generation=old.edge_generation,edge_source_ns=old.edge_source_ns)
 action=replace(action,**dict({'source_time_ns':old.source.original+150_000_000},**(changes or {})))
 def send():
  if batch:r.heartbeat_inputs()
  return d.dispatch_parsed(parse_action(encode_action(action)),r.now,authenticated_participant=participant,proof=proof or r.proof,owned_received_ns=deadline-1 if native=='default' else native)
 if batch:
  with d.ingress_batch(lambda:r.now):return send()
 with d.ingress_batch(lambda:r.now):r.heartbeat_inputs()
 return send()

@pytest.mark.parametrize('delta',[-1,0,1])
def test_native_receipt_strict_prior_deadline(delta):
 r,old,deadline=gap_rig();ack=send_gap(r,old,deadline,native=deadline+delta)
 assert ack.reason=='y_enabled'
 assert (r.dispatcher.y_gesture.mode=='disable_hold')is(delta<0)
 assert r.dispatcher._leases['y:global'].source.original==old.source.original+150_000_000
 assert old.source.earliest_ns+INPUT_LIFETIME_NS==deadline

@pytest.mark.parametrize('fault',['no_policy','no_batch','missing_native','bool_native','future_native','native_late','prior_tick','native_expiry','cancel','different_lease','different_context','reset','input_loss','focus','tracking','health','clock','stop','session','config','model','scene','calibration','released','edge','edge_source','source_stale','source_future','source_reordered','sequence_reordered','wrong_participant','proof_expired'])
def test_no_revive_or_authority_override(fault):
 r,old,deadline=gap_rig();d=r.dispatcher;kw={}
 if fault=='no_policy':d.y_hold_policy=None
 elif fault=='no_batch':kw['batch']=False
 elif fault=='missing_native':kw['native']=None
 elif fault=='bool_native':kw['native']=True
 elif fault=='future_native':kw['native']=r.now+1
 elif fault=='native_late':kw['native']=deadline
 elif fault in('prior_tick','native_expiry'):d.y_gesture.tick(deadline,context=d._y_context(),eligible=True)
 elif fault=='cancel':d.y_gesture.cancel()
 elif fault=='different_lease':d._leases['y:global']=replace(old,source=replace(old.source,earliest_ns=old.source.earliest_ns-1))
 elif fault=='different_context':d.y_gesture.context=('other',)
 elif fault=='reset':r.s._reset_serial+=1
 elif fault=='input_loss':r.s.input_loss_revision+=1
 elif fault in('focus','health','clock'):
  key={'focus':'focused','health':'healthy','clock':'clock_valid'}[fault];r.s.set_health(r.now,**{key:False});r.s.set_health(r.now,**{key:True})
 elif fault=='tracking':r.s.set_tracking('left',False,r.now);r.s.set_tracking('left',True,r.now)
 elif fault=='stop':r.s.stop('B','operator',r.s.session_epoch,r.now)
 elif fault=='session':r.s.session_epoch+='-new'
 elif fault=='config':r.s.config_hash+='-new'
 elif fault=='model':r.s.model_hash+='-new'
 elif fault=='scene':r.s.scene_revision+=1
 elif fault=='calibration':r.s.calibration_revision+=1
 elif fault=='released':kw['changes']={'pressed':False}
 elif fault=='edge':kw['changes']={'edge_generation':old.edge_generation+2}
 elif fault=='edge_source':kw['changes']={'edge_source_ns':old.edge_source_ns+1}
 elif fault=='source_stale':kw['changes']={'source_time_ns':old.source.original}
 elif fault=='source_future':kw['changes']={'source_time_ns':r.now+1}
 elif fault=='source_reordered':kw['changes']={'source_time_ns':old.source.original-1}
 elif fault=='sequence_reordered':kw['changes']={'sequence':old.sequence-1}
 elif fault=='wrong_participant':kw['participant']='other'
 elif fault=='proof_expired':kw['proof']=replace(r.proof,expires_ns=r.now-1)
 try:send_gap(r,old,deadline,**kw)
 except ValueError:pass
 assert d.y_gesture.mode!='disable_hold' or fault in('wrong_participant','source_stale','source_future','source_reordered','sequence_reordered','proof_expired','edge','edge_source')
 # Rejected packets grant no operation. The mandatory final tick expires the
 # unchanged previous original rather than resurrecting it on a later sample.
 d.tick(r.now)
 assert d.y_gesture.mode is None and len(r.requests)==0

@pytest.mark.parametrize('delta',[-1,0,1])
def test_original_overlap_strict_prior_proof_and_source_boundaries(delta):
 old=SourceTime('xr',1_000_000_000,1_000_000_000,1_150_000_000,original_ns=1_000_000_000)
 current=SourceTime('xr',1_100_000_000,old.proof_expires_ns+delta,2_000_000_000,original_ns=1_100_000_000)
 assert ActionDispatcher._original_sources_overlap(old,current,'xr')is(delta<0)
 old=replace(old,proof_expires_ns=2_000_000_000)
 current=replace(current,latest_ns=old.earliest_ns+INPUT_LIFETIME_NS+delta)
 assert ActionDispatcher._original_sources_overlap(old,current,'xr')is(delta<0)

@pytest.mark.parametrize('value',[None,True,'unknown'])
def test_profile_rejects_nonexact_y_hold_policy(tmp_path,value):
 raw=json.loads(CLOUD.read_text());raw['y_hold_policy']=value;p=tmp_path/'bad.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='owned_disable_hold'):SimulationProfile.load(p)

@pytest.mark.parametrize('missing',['operator_control_delivery_policy','operator_handoff_witness_policy','y_release_policy'])
def test_profile_requires_explicit_owned_dependencies(tmp_path,missing):
 raw=json.loads(CLOUD.read_text());raw.pop(missing);p=tmp_path/'bad.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)

def test_policy_scope_and_absent_default():
 assert ActionDispatcher.__init__.__kwdefaults__['y_hold_policy']is None
 assert [p.name for p in CLOUD.parent.glob('*.json')if json.loads(p.read_text()).get('y_hold_policy')is not None]==[CLOUD.name]
 raw=json.loads(CLOUD.read_text());raw.pop('y_hold_policy');assert raw.get('y_hold_policy')is None


@pytest.mark.parametrize('owned',[False,True])
def test_real_browser_pump_forwards_only_actual_owned_native_receipt(monkeypatch,owned):
 from browser_actions import BrowserActions
 import browser_actions
 r,old,deadline=gap_rig();d=r.dispatcher;events=[]
 for kind,channel,pressed in (('tracking','left',True),('tracking','right',True),('focus','global',True),('neutral','global',True),('release','left',False),('release','right',False)):
  edge=r.states[('grip'if kind=='release'else kind,channel)]
  action=r.action(kind,channel,pressed=pressed,edge_generation=edge[1],edge_source_ns=edge[2]);raw=encode_action(action)
  events.append(dict(kind='action',parsed_action=parse_action(raw),data=raw,participant_id='operator',received_ns=deadline-1))
 action=replace(r.action('y',pressed=True,edge_generation=old.edge_generation,edge_source_ns=old.edge_source_ns),source_time_ns=old.source.original+150_000_000);raw=encode_action(action)
 events.append(dict(kind='action',parsed_action=parse_action(raw),data=raw,participant_id='operator',received_ns=deadline-1))
 if owned:
  for event in events:event['control_provenance']={'policy':'owned_native_control_v1','worker_pid':123,'worker_generation':[1]}
 b=BrowserActions.__new__(BrowserActions);b.closed=False;b.runtime=NS(supervisor=r.s);b.dispatcher=d;b.proof=r.proof;b.rows=[]
 b.counts=dict(actions=0,acks=0,ack_offer_losses=0,unqualified_clock=0)
 b.route=NS(transport=NS(offer_dispatch_ack=lambda ack:True),sync_revision=lambda:None,take_control_events=lambda:events)
 b.poll_clock=lambda:True
 monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:r.now)
 b.pump([])
 assert (d.y_gesture.mode=='disable_hold')is owned
 row=next(row for row in b.rows if row.get('kind')=='action' and decode_action(bytes.fromhex(row['raw_hex'])).action_type=='y')
 assert row['native_received_ns']==deadline-1
 assert row['y_hold_continuity']['reason']==('continued'if owned else'native_before_expiry')
 assert row['y_hold_continuity']['previous']==asdict(old.source)
 assert b.rows[-1]['kind']=='ingress_batch'


def test_recovery_handler_remains_irreversible_and_cannot_use_overlap():
 r,old,deadline=gap_rig();d=r.dispatcher;d.y_state_handler=lambda*a:True
 ack=send_gap(r,old,deadline)
 assert ack.reason=='y_recovery_modifier' and d.y_gesture.mode is None
 assert d.y_hold_continuity is None

@pytest.mark.parametrize('raw',[b'{}',b'not JSON',b'{"version":1,"version":2}'])
def test_malformed_current_packet_and_final_batch_exception_cannot_extend_hold(raw):
 r,old,deadline=gap_rig();d=r.dispatcher
 with d.ingress_batch(lambda:r.now):
  with pytest.raises(ValueError):parse_action(raw)
 assert d.y_gesture.mode is None and d._leases['y:global'].source==old.source
 r,old,deadline=gap_rig();d=r.dispatcher
 with pytest.raises(RuntimeError):
  with d.ingress_batch(lambda:r.now):raise RuntimeError('interrupted batch')
 assert d.y_gesture.mode is None and not d._ingress_batch_active


@pytest.mark.parametrize('changes',[{'y_release_policy':None},{'handoff_witness_policy':None},{'y_hold_policy':'unknown'}])
def test_constructor_requires_exact_explicit_dependencies(changes):
 from test_enable_actions import OperationRig
 r=OperationRig();kwargs=dict(select=lambda*a:None,y_release_policy=COMPLETED_RELEASE_POLICY,
  state_witness_policy='pose_true_edge_generations_v2',ingress_policy='complete_owned_ingress_before_expiry_v1',
  handoff_witness_policy='overlapping_original_true_edges_v1',y_hold_policy=OWNED_DISABLE_HOLD_POLICY)
 kwargs.update(changes)
 with pytest.raises(ValueError,match='owned_disable_hold'):ActionDispatcher(r.s,**kwargs)

@pytest.mark.parametrize('final_elapsed',[49_999_999,50_000_000,50_000_001])
def test_final_batch_tick_retains_unchanged_original200ms_boundary(final_elapsed):
 r,old,deadline=gap_rig();d=r.dispatcher
 with d.ingress_batch(lambda:r.now+final_elapsed):
  r.heartbeat_inputs()
  a=replace(r.action('y',pressed=True,edge_generation=old.edge_generation,edge_source_ns=old.edge_source_ns),source_time_ns=old.source.original+50_000_002)
  ack=d.dispatch_parsed(parse_action(encode_action(a)),r.now,authenticated_participant='operator',proof=r.proof,owned_received_ns=deadline-1)
  assert ack.accepted and d.y_gesture.mode=='disable_hold'
 assert (d.y_gesture.mode=='disable_hold')is(final_elapsed<50_000_001)
