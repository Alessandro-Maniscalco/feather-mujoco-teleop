import copy
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from runtime_oracles import delivery_counters_oracle


def endpoint(at=101):
    return {'source_sample_ns':at,'source':{'send_offer_rejected':7,'local_command_rejected':1,'pending_expired':2},
        'owner':{'input_offer_drops':0,'ack_offer_drops':3},
        'parent_source':{'command_offer_rejected':0,'ack_offer_rejected':0},
        'transport':{'sample_ns':at,'parent_ack_offer_rejected':3,'rejections':{'action_receive_capacity':4},'native':{k:0 for k in ('intent_handoff_dropped','intent_handoff_replaced','decoded_handoff_dropped','decoded_handoff_replaced')}}}


def test_startup_loss_is_retained_but_nominal_is_separately_proven():
    before=endpoint(90);after=endpoint()
    checks,evidence=delivery_counters_oracle(before,after,100)
    assert all(checks.values()) and all(v==0 for v in evidence['deltas'].values())
    assert evidence['before']['source']['send_offer_rejected']==7


def test_new_capacity_loss_and_nonadvancing_or_missing_endpoint_cannot_pass():
    before=endpoint(90)
    after=endpoint();after['transport']['rejections']['ack_receive_capacity']=1
    assert not delivery_counters_oracle(before,after,100)[0]['no_nominal_offer_or_capacity_loss']
    for at in (99,100,None):
        assert not delivery_counters_oracle(before,endpoint(at),100)[0]['no_nominal_offer_or_capacity_loss']


def test_counter_reset_or_missing_source_is_not_zero_loss():
    before=endpoint(90);after=endpoint();after['source']['send_offer_rejected']=0
    checks,_=delivery_counters_oracle(before,after,100)
    assert not checks['nominal_delivery_counters_coherent']
    del after['source']['send_offer_rejected']
    assert not delivery_counters_oracle(before,after,100)[0]['no_nominal_offer_or_capacity_loss']


def test_publish_failure_invalid_packet_and_native_handoff_replacement_are_not_hidden():
    before=endpoint(90)
    for reason in ('intent_publish_failed_left','acks_sent_publish_failed','invalid_ack','decoded_without_capture_identity'):
        after=endpoint();after['transport']['rejections'][reason]=1
        checks,evidence=delivery_counters_oracle(before,after,100)
        assert checks['no_nominal_offer_or_capacity_loss']
        assert not checks['no_nominal_native_rejection_or_handoff_loss']
        assert evidence['native_deltas']['rejections.'+reason]==1
    for key in ('intent_handoff_dropped','intent_handoff_replaced','decoded_handoff_dropped','decoded_handoff_replaced'):
        after=endpoint();after['transport']['native'][key]=1
        assert not delivery_counters_oracle(before,after,100)[0]['no_nominal_native_rejection_or_handoff_loss']
        del after['transport']['native'][key]
        assert not delivery_counters_oracle(before,after,100)[0]['nominal_delivery_counters_coherent']
