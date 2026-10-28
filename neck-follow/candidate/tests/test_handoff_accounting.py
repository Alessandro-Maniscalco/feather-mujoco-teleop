"""Adversarial complete original-payload and publication/read accounting."""
import copy
import json
from pathlib import Path
import sys
import threading

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from handoff_accounting import (ENDPOINTS,POLICY,account_latest_handoffs,
    finalize_latest_handoffs,reconcile_endpoint)
from teleop_v2.audited_latest import AuditedLatestSlot
from test_audited_latest import pose,decoded


def receipt(endpoint):
    kind='decoded' if endpoint=='decoded' else 'pose-wire' if endpoint.startswith('send_') else 'pose-event'
    slot=AuditedLatestSlot(endpoint,kind)
    def value(seq):
        return decoded(seq,seq*100) if kind=='decoded' else pose(seq,side=endpoint.rsplit('_',1)[1],event=kind=='pose-event')
    try:
        slot.put_nowait(value(31));slot.put_nowait(value(32));slot.get_nowait()
        slot.put_nowait(value(33))  # Exact last pending item is retired at close.
        return slot.evidence()
    finally:slot.close()


def fixture():
    endpoints={name:receipt(name) for name in ENDPOINTS}
    at=max(row['taken_ns'] for row in endpoints.values())+1
    delivery={'before':{'transport':{'sample_ns':0,'native':{'intent_handoff_replaced':0,'decoded_handoff_replaced':0}}},
        'after':{'transport':{'sample_ns':at,'native':{'intent_handoff_replaced':2,'decoded_handoff_replaced':1}}},
        'native_deltas':{'intent_handoff_dropped':0,'decoded_handoff_dropped':0,'intent_handoff_replaced':2,'decoded_handoff_replaced':1}}
    return endpoints,delivery


def retally(journal):
    journal['records']=len(journal['rows'])
    journal['bytes']=sum(4+len(json.dumps(row,separators=(',',':')).encode()) for row in journal['rows'])


def test_larger_pose_history_slot_requires_exact_declared_policy_and_complete_original_accounting():
    from teleop_v2.ingress_history import POLICY as HISTORY_POLICY
    from test_ingress_history import setup
    *_,event,parsed=setup()
    event['kind']='intent'
    slot=AuditedLatestSlot('received_left','pose-event',HISTORY_POLICY['received_pose_slot_bytes'])
    try:
        slot.put_nowait(event)
        assert slot.get_nowait()==event
        value=slot.evidence()
        assert reconcile_endpoint(value,'received_left',pose_history_policy=HISTORY_POLICY)['copies']==1
        with pytest.raises(ValueError):reconcile_endpoint(value,'received_left')
        with pytest.raises(ValueError):reconcile_endpoint(value,'received_left',pose_history_policy={})
        value['producer']['dropped']=1
        with pytest.raises(ValueError):reconcile_endpoint(value,'received_left',pose_history_policy=HISTORY_POLICY)
    finally:slot.close()


def test_all_five_endpoints_account_original_replacements_reads_and_last_retirement():
    endpoints,delivery=fixture()
    checks,evidence=account_latest_handoffs(endpoints,delivery,owned_sources_closed=True)
    assert all(checks.values()),evidence
    for row in evidence['endpoints'].values():
        assert row['publications']==3 and row['copies']==1 and row['raw_overwrites']==1
        assert row['last_pending_retired_at_owned_close']
        assert row['replacement_edges'][0]['disposition']=='superseded_before_copy'


@pytest.mark.parametrize('attack',[
    'missing_offer','missing_publication','missing_copy','missing_ack','truncated',
    'inflight_tail','changed_source_label','changed_original_packet','changed_read_binding',
    'wrong_pending_identity','wrong_overwrite_counter','future_read','wrong_context',
    'wrong_slot_id','wrong_approval','duplicate_copy','noninteger_counter',
])
def test_missing_or_inconsistent_evidence_cannot_qualify(attack):
    value=receipt('received_left');producer=value['producer'];consumer=value['consumer']
    offers=[row for row in producer['rows'] if row[0]=='offer']
    if attack=='missing_offer':producer['rows'].remove(offers[0])
    elif attack=='missing_publication':producer['rows'].remove(next(row for row in producer['rows'] if row[0]=='publish'))
    elif attack=='missing_copy':consumer['rows']=[row for row in consumer['rows'] if row[0]!='copy']
    elif attack=='missing_ack':consumer['rows']=[row for row in consumer['rows'] if row[0]!='ack']
    elif attack=='truncated':producer['dropped']=1
    elif attack=='inflight_tail':consumer['tail_in_progress_bytes']=12
    elif attack=='changed_source_label':offers[0][5]+=1
    elif attack=='changed_original_packet':offers[0][11]['wire_b64']='e30='
    elif attack=='changed_read_binding':consumer['rows'][0][5]='0'*64
    elif attack=='wrong_pending_identity':value['pending']['identity']=value['pending']['identity'][:2]
    elif attack=='wrong_overwrite_counter':value['raw_overwrites']+=1
    elif attack=='future_read':consumer['rows'][0][4]=value['taken_ns']+1
    elif attack=='wrong_context':producer['rows'][0][2][3]='right'
    elif attack=='wrong_slot_id':value['slot_id']=''
    elif attack=='wrong_approval':value['approval_sha256']='0'*64
    elif attack=='duplicate_copy':consumer['rows']+=copy.deepcopy(consumer['rows'])
    elif attack=='noninteger_counter':value['raw_overwrites']=True
    retally(producer);retally(consumer)
    with pytest.raises(ValueError):reconcile_endpoint(value,'received_left')


def test_counter_window_and_quiescence_are_required_not_just_final_totals():
    endpoints,delivery=fixture();delivery['after']['transport']['sample_ns']=0
    checks,_=account_latest_handoffs(endpoints,delivery,owned_sources_closed=True)
    assert not checks['latest_handoff_raw_counters_match_journals']
    endpoints,delivery=fixture();checks,_=account_latest_handoffs(endpoints,delivery,owned_sources_closed=False)
    assert not checks['latest_handoff_owned_sources_closed']
    endpoints.pop('decoded');checks,_=account_latest_handoffs(endpoints,delivery,owned_sources_closed=True)
    assert not checks['latest_handoff_endpoint_evidence_complete']


def test_read_before_ack_race_is_delivered_not_falsely_declared_lost():
    slot=AuditedLatestSlot('send_left','pose-wire');copied=threading.Event();resume=threading.Event();returned=[]
    append=slot.consumer_journal.append
    def paused(row):
        result=append(row)
        if row[0]=='copy':copied.set();assert resume.wait(2)
        return result
    slot.consumer_journal.append=paused
    worker=None
    try:
        first=pose(31);slot.put_nowait(first)
        worker=threading.Thread(target=lambda:returned.append(slot.get_nowait()));worker.start()
        assert copied.wait(2);slot.put_nowait(pose(32));resume.set();worker.join(2)
        assert not worker.is_alive() and returned==[first]
        result=reconcile_endpoint(slot.evidence(),'send_left')
        assert result['replacement_edges'][0]['disposition']=='copied_during_replacement'
        assert result['copies']==1 and result['last_pending_retired_at_owned_close']
    finally:
        resume.set()
        if worker is not None:worker.join(2)
        slot.close()


def test_approved_finalizer_changes_only_accounted_replacement_predicate():
    endpoints,delivery=fixture()
    result={'checks':{'no_nominal_native_rejection_or_handoff_loss':False,
        'delivery_counter_endpoints_fresh':True,'nominal_delivery_counters_coherent':True,
        'no_nominal_offer_or_capacity_loss':False},'delivery_counters':delivery,
        'operator':{'alive':False},'action_route':{'client':{'alive':False}},
        'native_route':{'transport':{'native_exit_code':0,'owned_ports_closed':True,'latest_handoffs':endpoints}}}
    before=copy.deepcopy(result);finalize_latest_handoffs(result,{'latest_handoff_policy':{'id':'unapproved'}})
    assert result==before
    finalize_latest_handoffs(result,{'latest_handoff_policy':POLICY})
    assert result['checks']['no_nominal_native_rejection_or_handoff_loss']
    assert result['checks']['no_nominal_offer_or_capacity_loss'] is False
    assert result['latest_handoff_accounting']['legacy_zero_replacement_predicate'] is False
    result['delivery_counters']['native_deltas']['intent_handoff_dropped']=1
    finalize_latest_handoffs(result,{'latest_handoff_policy':POLICY})
    assert not result['checks']['no_nominal_native_rejection_or_handoff_loss']
