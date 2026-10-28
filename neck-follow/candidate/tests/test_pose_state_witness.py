"""Fresh acquired states renew exact live edges; loss never revives a grab."""
from dataclasses import replace
import json,subprocess,os,shutil
import pytest
from teleop_v2.actions import ActionDispatcher
from teleop_v2.transport import encode_intent,decode_intent,ParsedIntent
from teleop_v2.model import PROJECT,SimulationProfile
from test_actions import ActionRig
from test_transport import message
MS=1_000_000;POLICY='pose_true_edge_generations_v2'

def setup():
 r=ActionRig();old=r.dispatcher
 r.dispatcher=ActionDispatcher(r.s,select=old.select,state_witness_policy=POLICY)
 r.heartbeat_inputs();assert r.send(r.wire_grab()).accepted
 return r

def binding(r,side='left'):
 return tuple(r.dispatcher._leases[k].edge_generation for k in('tracking:'+side,'grip:'+side,'focus:global'))

def submit(r,sequence=1,*,bound=None):
 i=r.intent(sequence=sequence)
 return r.dispatcher.submit_bound_intent(i,binding(r)if bound is None else bound,r.now)

def test_new_original_pose_keeps_exact_edges_fresh_without_rewriting_action_cursors():
 r=setup();d=r.dispatcher;original=dict(d._leases);cursors=dict(d._cursors);start=r.now
 for n,delta in enumerate((90,180,270,360),1):
  r.refresh(start+delta*MS);d.tick(r.now);assert submit(r,n);d.tick(r.now)
  assert r.s.channels['left'].grabbed and r.s.focused
 assert all(d._leases[k]is v for k,v in original.items())
 assert all(d._cursors[k]is v for k,v in cursors.items())
 assert d._leases['tracking:left'].source.original<r.now-200*MS
 assert d._fresh_state('tracking:left',True,r.now)
 assert not d._fresh_state('neutral:global',True,r.now)
 assert len(d._intent_state_witnesses)==1

@pytest.mark.parametrize('age',[200_000_000,200_000_001,300_000_000])
def test_no_new_pose_can_revive_an_expired_physical_edge(age):
 r=setup();assert submit(r);original=r.now;r.refresh(original+age);r.dispatcher.tick(r.now)
 assert not submit(r,2)
 assert not r.s.channels['left'].grabbed and not r.s.channels['left'].tracked

@pytest.mark.parametrize('change',['release','tracking','focus','stop','scene','clock','reconnect'])
def test_old_pose_witness_cannot_cross_a_physical_or_authority_fence(change):
 r=setup();assert submit(r);d=r.dispatcher;oldstamp=r.s.stamp('left');r.refresh(r.now+10*MS)
 if change=='release':r.state('release',False,'left')
 elif change=='tracking':r.state('tracking',False,'left')
 elif change=='focus':r.state('focus',False)
 elif change=='stop':r.s.stop('test','operator',r.s.session_epoch,r.now)
 elif change=='scene':r.s.revise(r.now,scene_revision=r.s.scene_revision+1)
 elif change=='clock':r.s.revise(r.now,source_clock_epoch='new-clock')
 else:
  r.s.disconnect(r.s.session_epoch,r.now);r.s.connect('operator','new-session',r.now,authenticated=True)
 i=replace(r.intent(sequence=2),stamp=oldstamp)
 assert not d.submit_bound_intent(i,(0,1,0),r.now)
 assert not r.s.channels['left'].grabbed

@pytest.mark.parametrize('bound',[(),(0,1),(0,1,0,0),(0,True,0),(-1,1,0),(0,2,0),(0,1,1),[0,1,0],None])
def test_malformed_or_wrong_existing_edges_cannot_grant_or_renew(bound):
 r=setup();before=dict(r.dispatcher._leases);i=r.intent(sequence=1)
 assert not r.dispatcher.submit_bound_intent(i,bound,r.now)
 assert r.s.channels['left'].latest is None and not r.dispatcher._intent_state_witnesses
 assert before==r.dispatcher._leases

def test_pose_from_one_arm_does_not_renew_other_arm_tracking():
 r=setup();start=r.now
 for n,t in enumerate((90,180,270),1):
  r.refresh(start+t*MS);r.dispatcher.tick(r.now);assert submit(r,n)
 assert r.s.channels['left'].tracked and not r.s.channels['right'].tracked
 assert r.s.focused

def test_legacy_policy_cannot_adopt_a_new_state_binding():
 r=ActionRig();assert r.send(r.wire_grab()).accepted
 assert not r.dispatcher.submit_bound_intent(r.intent(),binding(r),r.now)
 assert not r.dispatcher._intent_state_witnesses

@pytest.mark.parametrize('fault',['source','frame','replay','unacquired'])
def test_an_unadmitted_pose_never_refreshes_states(fault):
 r=setup();d=r.dispatcher;i=r.intent(sequence=1)
 if fault=='source':i=replace(i,source=replace(i.source,earliest_ns=i.source.earliest_ns-200*MS,latest_ns=i.source.latest_ns-200*MS))
 elif fault=='frame':i=replace(i,presented_frame=replace(i.presented_frame,valid_until_ns=r.now))
 elif fault=='replay':assert d.submit_bound_intent(i,binding(r),r.now)
 else:r.s.channels['left'].grabbed=False
 before=dict(d._intent_state_witnesses)
 assert not d.submit_bound_intent(i,binding(r),r.now)
 assert d._intent_state_witnesses==before

def test_strict_wire_v1_stays_identical_v2_preserves_all_original_fields_and_bytes():
 old=message();raw=encode_intent(old);assert json.loads(raw)['version']==1
 assert decode_intent(raw).state_binding is None
 value=replace(old,state_binding=(0,1,2));encoded=encode_intent(value);assert len(encoded)<=1200
 assert decode_intent(encoded)==value and ParsedIntent(encoded).raw==encoded
 assert encode_intent(decode_intent(raw))==raw
 node=os.environ.get('TELEOP_NODE')or shutil.which('node')or 'node'
 code="import{readJson,encodeIntent}from './operator/camera/control-wire.mjs';import fs from 'node:fs';process.stdout.write(Buffer.from(encodeIntent(readJson(new Uint8Array(fs.readFileSync(0))))));"
 js=subprocess.run([node,'--input-type=module','-e',code],cwd=PROJECT,input=encoded,capture_output=True,check=True).stdout
 assert decode_intent(js)==value

@pytest.mark.parametrize('version,bound',[(1,[0,1,0]),(2,None),(2,[]),(2,[0,1]),(2,[True,1,0]),(2,[0,1.5,0]),(2,[-1,1,0]),(2,[2**63,1,0])])
def test_version_and_binding_are_strict_not_a_legacy_extra_field(version,bound):
 obj=json.loads(encode_intent(message()));obj['version']=version
 if bound is not None:obj['state_binding']=bound
 with pytest.raises(ValueError):decode_intent(json.dumps(obj).encode())

@pytest.mark.parametrize('mutation',[{'operator_state_witness_policy':'other'},{'operator_streaming_policy':None}])
def test_profile_requires_original_acquired_frame_streaming(tmp_path,mutation):
 raw=json.loads((PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-short1-rest02-v070-head60-prospective.json').read_text());raw['operator_state_witness_policy']=POLICY;p=tmp_path/'profile.json';p.write_text(json.dumps(raw));SimulationProfile.load(p)
 raw.update(mutation);p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)

@pytest.mark.parametrize('enabled',[False,True])
def test_actual_browser_owner_admits_binding_only_with_explicit_dispatcher_policy(monkeypatch,enabled):
 from types import SimpleNamespace
 from queue import Empty
 from teleop_v2.transport import WireIntent
 import sys
 sys.path.insert(0,str(PROJECT/'tools'));import browser_actions
 r=setup()if enabled else ActionRig()
 if not enabled:assert r.send(r.wire_grab()).accepted
 class Transport:
  def take_browser_clock_receipt(self):raise Empty
 owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions)
 owner.closed=False;owner._body_owner=True;owner._clock_failed=False;owner.proof=r.proof;owner.rows=[]
 owner.runtime=SimpleNamespace(supervisor=r.s,configuration=SimpleNamespace(arm_control_policy='ik_position_v1'))
 owner.route=SimpleNamespace(transport=Transport(),take_control_events=lambda:[]);owner.dispatcher=r.dispatcher
 owner.counts=dict(intents=0,intents_admitted=0,unqualified_clock=0,invalid_history=0)
 i=r.intent(sequence=1);s=i.stamp;ref=i.presented_frame.reference
 w=WireIntent('sim',s.session_epoch,'operator','left',s.grab_generation,s.stop_generation,1,i.source.original,
  'xr',s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision,i.goal.position,i.goal.orientation,
  ref.epoch,ref.frame_id,ref.profile_hash,r.now,r.frame.valid_until_ns,binding(r))
 raw=encode_intent(w);event=dict(data=raw,parsed_intent=ParsedIntent(raw),participant_id='operator',received_ns=r.now)
 monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:r.now)
 owner.pump([event]);row=owner.rows[-1]
 assert row['admitted']is enabled and row['state_witness_adopted']is enabled
 assert row['raw_hex']==raw.hex()
 assert row['admission_reason']==('latest_replaced'if enabled else'physical_state_binding')
 if enabled:assert r.dispatcher._intent_state_witnesses['left'][0].source.original==w.source_time_ns
