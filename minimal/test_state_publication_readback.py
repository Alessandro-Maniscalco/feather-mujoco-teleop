import base64,copy,json
import pytest
from state_publication_readback import analyze

def sample(t,pressed=True):return dict(source_ns=str(t),focus=pressed,neutral=False,b=False,y=False,controllers={s:dict(tracked=True,grip=True)for s in ('left','right')})
def fixture(times=(1_000_000_000,1_020_000_000,1_040_000_000)):
 samples=[sample(t)for t in times];events=[]
 for i,t in enumerate(times):
  p=dict(kind='action',action_type='focus',channel='global',source_time_ns=t,action_id=str(i),payload=dict(pressed=True))
  events.append(dict(kind='offer-receipt',accepted=True,packet=dict(kind='action',bytes=base64.b64encode(json.dumps(p).encode()).decode())))
 return [dict(kind='browser_snapshot',samples=samples,http=dict(start=0,end=len(events),rows=events))]

def test_exact_acquired_publications_have_observed_internal_gaps_only():
 r=analyze(fixture());assert r['literal_explicit_heartbeat50ms']=='Pass observed internal gaps only'
 assert not r['s08_admission'] and r['publication20ms_status'].startswith('Superseded')

def test_receipts_feedback_and_display_cannot_fill_real_source_gap():
 rows=fixture((1_000_000_000,1_060_000_000));h=rows[0]['http']
 h['rows'].append(dict(kind='feedback-receipt',received_ns='1020000000'));h['end']+=1
 rows[0]['draws']=[dict(began_ns='1040000000')]
 r=analyze(rows);assert r['literal_explicit_heartbeat50ms']=='Fail'
 assert r['acquired']['maximum_gap_ns']==60_000_000
 assert r['current_publication_policy']['hard_maximum_gap_ns']is None
 assert r['current_publication_policy']['cadence_observations_only']is True

def test_conflicting_original_acquisition_or_http_window_is_rejected():
 rows=fixture();rows.append(copy.deepcopy(rows[0]));rows[1]['samples'][0]['focus']=False
 with pytest.raises(ValueError,match='conflicting_original_acquisition'):analyze(rows)
 rows=fixture();rows[0]['http']['start']=1;rows[0]['http']['end']+=1
 with pytest.raises(ValueError,match='http_original_history_gap'):analyze(rows)

def test_retry_same_original_cannot_renew_heartbeat():
 rows=fixture((1_000_000_000,1_060_000_000));h=rows[0]['http'];h['rows'].append(copy.deepcopy(h['rows'][0]));h['end']+=1
 assert analyze(rows)['explicit_physical_publication']['focus:global']['samples']==2
 assert analyze(rows)['literal_explicit_heartbeat50ms']=='Fail'

def test_fake_or_wrong_acquired_state_is_rejected():
 rows=fixture();rows[0]['samples'][1]['focus']=False
 with pytest.raises(ValueError,match='differs_from_acquisition'):analyze(rows)
 rows=fixture();rows[0]['samples'].pop(1)
 with pytest.raises(ValueError,match='missing_internal_acquisition'):analyze(rows)

def test_empty_physical_evidence_is_incomplete():
 rows=fixture();h=rows[0]['http'];h['rows']=[dict(kind='feedback-receipt')];h['end']=1
 assert analyze(rows)['literal_explicit_heartbeat50ms'].startswith('Incomplete')

def test_adopted_bound_pose_requires_exact_original_offer_and_acquired_TRUE():
 rows=fixture();t=1_020_000_000;p=dict(kind='intent',version=2,source_time_ns=t,channel='left',session_epoch='s',grab_generation=1,stop_generation=0,calibration_revision=1,state_binding=[0,1,0]);raw=json.dumps(p).encode();h=rows[0]['http'];h['rows'].append(dict(kind='offer-receipt',accepted=True,packet=dict(kind='intent',bytes=base64.b64encode(raw).decode())));h['end']+=1
 admission=dict(kind='intent',admitted=True,state_witness_adopted=True,raw_hex=raw.hex())
 r=analyze(rows,[admission]);assert r['admitted_bound_TRUE_pose_count']==1 and not r['s08_admission']
 rows[0]['samples'][1]['controllers']['left']['grip']=False
 with pytest.raises(ValueError,match='not_acquired_true'):analyze(rows,[admission])

def test_rejected_offer_never_counts_as_publication():
 rows=fixture();rows[0]['http']['rows'][1]['accepted']=False
 r=analyze(rows);assert r['explicit_physical_publication']['focus:global']['samples']==2


def test_compact_offer_joins_exact_newest_original_without_fabricated_bytes():
 from state_publication_readback import offered_original
 rows=fixture();t=1_020_000_000
 p=dict(kind='intent',version=2,source_time_ns=t,channel='left',session_epoch='s',grab_generation=1,stop_generation=0,calibration_revision=1,state_binding=[0,1,0]);raw=json.dumps(p).encode();h=rows[0]['http']
 original=base64.b64encode(raw).decode();wire=dict(kind='intent',encoding='compact_original_history_v1',history=[original])
 h['rows'].append(dict(kind='offer-receipt',accepted=True,packet=wire));h['end']+=1
 admission=dict(kind='intent',admitted=True,state_witness_adopted=True,raw_hex=raw.hex())
 assert analyze(rows,[admission])['admitted_bound_TRUE_pose_count']==1
 assert offered_original(wire)==raw and 'bytes'not in wire
 for change in ({'bytes':original},{'encoding':'unknown'},{'history':[]},{'history':[original]*4},{'history':['!']},{'history':[base64.b64encode(b'x'*1201).decode()]}):
  with pytest.raises(ValueError):offered_original({**wire,**change})
