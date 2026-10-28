"""Bounded rolling adapter tests; original wire path and full-session sample count."""
from dataclasses import asdict
from types import SimpleNamespace
import base64,json,pickle,time,resource,os
import pytest
from read_g4_campaign import ActionEvidence
from rolling_g4 import SparseOriginals,critical_browser
from teleop_v2.actions import WireAction,WireAck,encode_action,encode_ack,decode_action,decode_ack
from teleop_v2.domain import GenerationStamp

def test_7350s_at_60hz_state_ack_selection_stays_bounded_and_pins_exact_originals():
 stamp=GenerationStamp('session',0,0,'config','model',0,0)
 e=ActionEvidence(decode_action,decode_ack);e.recent_state_limit=64
 peak=0;started=time.monotonic();scale_seconds=int(os.environ.get("TELEOP_ROLLING_SCALE_SECONDS","60"));samples=scale_seconds*60
 for i in range(samples):
  aid='original-'+str(i);side='left' if i%2==0 else 'right'
  a=WireAction('tracking',aid,'robot','operator',side,stamp,i+1,1_000_000+i*16_666_667,'clock',True,1,1000)
  ack=WireAck('tracking',aid,i+1,'robot','operator',side,True,'tracking_state',a.source_time_ns+1000,stamp,(0,0))
  raw,ack_raw=encode_action(a),encode_ack(ack)
  e.consume(dict(kind='offer-receipt',packet=dict(kind='action',bytes=base64.b64encode(raw).decode())))
  e.consume(dict(kind='ack-receipt',bytes=base64.b64encode(ack_raw).decode(),clientAdmitted=True,received_ns=a.source_time_ns+2000))
  e.owner_action(dict(raw_hex=raw.hex(),ack=asdict(ack),ack_offered=True))
  if i%740==0:e.pin_event_ids([aid])
  peak=max(peak,len(e.accepted))
 assert not e.pending and len(e.recent_state_ids)<=64 and peak<=64+600
 assert len(e.event_action_ids)==(samples-1)//740+1
 assert all(e.accepted[aid]['owner_seen'] is True for aid in e.event_action_ids)
 print(json.dumps(dict(source_seconds=scale_seconds,source_hz=60,original_wire_actions=samples,event_ids=len(e.event_action_ids),peak_accepted=peak,elapsed_s=time.monotonic()-started,max_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*1024)))

def test_late_or_unadmitted_event_ids_fail_instead_of_inventing_success():
 e=ActionEvidence(None,None)
 with pytest.raises(ValueError,match='missing_or_not_client_admitted'):e.pin_event_ids(['missing'])
 e.accepted['superseded']=dict(client_admitted=False)
 with pytest.raises(ValueError,match='missing_or_not_client_admitted'):e.pin_event_ids(['superseded'])

def test_full_duration_high_rate_original_selector_keeps_sparse_lifecycle_only():
 selector=SparseOriginals();retained=0;bytes_retained=0;scale_seconds=int(os.environ.get("TELEOP_ROLLING_SCALE_SECONDS","60"));samples=scale_seconds*60
 def row(kind,pressed=True,generation=1):
  raw=json.dumps(dict(action_type=kind,channel='left',session_epoch='session',stop_generation=0,calibration_revision=0,payload=dict(pressed=pressed,edge_generation=generation))).encode()
  return dict(kind='action',raw_hex=raw.hex(),ack=dict(accepted=True),padding='original-owner-context'*80)
 high=[row(k) for k in ('presentation','head','body','tracking','focus','grip','b','y','neutral')]
 for i in range(samples):
  for r in high:
   if selector.action(r):retained+=1;bytes_retained+=len(base64.b64encode(pickle.dumps(r,protocol=5)))
 for generation in range(2,101):
  for kind in ('tracking','grip','release'):
   r=row(kind,generation=generation)
   assert selector.action(r);retained+=1;bytes_retained+=len(base64.b64encode(pickle.dumps(r,protocol=5)))
 assert retained<400 and bytes_retained<2*1024**2
 assert selector.event(dict(kind='minimal_runtime_event',event=dict(kind='operation')))
 assert not selector.event(dict(kind='minimal_runtime_event',event=dict(kind='collision_gate')))
 assert not selector.event(dict(kind='minimal_runtime_event',event=dict(kind='ik_refusal')))
 print(json.dumps(dict(source_seconds=scale_seconds,source_hz=60,high_rate_records=samples*len(high),retained=retained,retained_base64_bytes=bytes_retained)))

def test_critical_browser_retains_sparse_original_subrecords_and_proof():
 sample=dict(original_ns='123',markers=[dict(name='event_1_requested',original_ns='122')],grant_bindings=[],clock_proof=dict(epoch='original',lower='1'),samples=['large-high-rate-body']*10000,http=dict(rows=['large-high-rate-http']*10000))
 critical=critical_browser(sample,SimpleNamespace(accepted={}),7)
 assert critical['markers']==sample['markers'] and critical['clock_proof']==sample['clock_proof']
 assert 'samples' not in critical and 'http' not in critical and len(json.dumps(critical))<1000
 assert critical_browser(dict(original_ns='123',samples=['motion']),SimpleNamespace(accepted={}),8) is None


def test_quality_boundary_uses_current_original_proof_without_retiming():
 from qualify_record import inverse_marker
 marker=dict(original_ns=900,clock_proof=dict(epoch='clock',lower=-2,upper=2,established=1000,expires=2000,drift=0))
 with pytest.raises(ValueError,match='unavailable_or_expired|unavailable or expired'):inverse_marker(marker)
 assert inverse_marker(marker,observed_ns=1500)==(898,902)
 assert marker['original_ns']==900

def test_diagnostic_profiles_share_caps_and_formal_counts_stay_exact():
 import route_endurance as route
 import g4_campaign as campaign
 from pathlib import Path
 for name,value in [('g4_diagnostic_retention.json',route.g4_diagnostic_retention()),('g4_rolling_retention.json',route.g4_rolling_retention())]:
  p=Path(__file__).parent/name
  assert route.load_g4_retention(p,campaign.digest(p),session_seconds=7350)==value
  assert campaign.load_retention(p,campaign.digest(p))==value
  assert route.g4_storage_bytes(value)==576*1024**2
 assert campaign.expected_counts()==dict(cold_starts=30,initial_grabs_per_arm=1,paired_tracking_recoveries=50,paired_routine_regrabs=49,fresh_grab_acks_per_arm=100,motion_seconds=7200,owner_session_seconds=7350,windows_30s=240)
