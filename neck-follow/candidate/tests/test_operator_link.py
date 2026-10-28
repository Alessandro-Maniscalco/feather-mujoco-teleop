"""Adversarial original-clock and measured-feedback operator-link boundaries."""
from queue import Queue, Empty
import json
import pytest
from teleop_v2.operator_link import NativeOperatorLink, pack, unpack, feedback

def link():
    channels={name:Queue(maxsize=8) for name in ('clock_proofs','clock_to_browser','view_feedback')}
    return NativeOperatorLink(channels,'browser-1'),channels

@pytest.mark.parametrize('forward,reverse,next_forward',[(0,0,0),(1_000_000,20_000_000,3_000_000),
    (80_000_000,2_000_000,40_000_000)])
@pytest.mark.parametrize('offset',[0,5_000_000_000_000,-5_000_000_000_000])
def test_asymmetric_remote_clock_proof_preserves_original_64bit_sources(forward,reverse,next_forward,offset):
    peer,channels=link();a=2**60+12345;b=a+offset+forward;c=b+100_000
    request=pack(dict(kind='request',nonce='once',clock_epoch='browser-1',local_sent_ns=a))
    assert peer.robot_receive(request,b,sent_ns=c)
    reply=peer.replies.get_nowait();assert peer.operator_receive(reply)
    assert channels['clock_to_browser'].get_nowait()==reply
    d=c-offset+reverse;e=d+500_000;f=e+offset+next_forward
    confirm=pack(dict(kind='confirm',nonce='once',clock_epoch='browser-1',browser_received_ns=d,browser_sent_ns=e))
    assert peer.robot_receive(confirm,f)
    receipt=channels['clock_proofs'].get_nowait();proof=receipt.proof
    assert (receipt.robot_sent_ns,receipt.browser_received_ns,receipt.browser_sent_ns,receipt.robot_received_ns)==(c,d,e,f)
    assert proof.clock_epoch=='browser-1' and proof.offset_lower_ns<=offset<=proof.offset_upper_ns
    event=e-123456;early,late=proof.bounds(event,f)
    assert early<=event+offset<=late and event==e-123456
    assert not peer.robot_receive(confirm,f+1)
    with pytest.raises(Empty):channels['clock_proofs'].get_nowait()

def test_replayed_request_does_not_renew_robot_timestamps_and_conflict_rejects():
    peer,_=link();raw=pack(dict(kind='request',nonce='same',clock_epoch='browser-1',local_sent_ns=100))
    assert peer.robot_receive(raw,1000,sent_ns=1001);first=peer.replies.get_nowait()
    assert peer.robot_receive(raw,2000,sent_ns=2001);assert peer.replies.get_nowait()==first
    value=unpack(raw);value['local_sent_ns']=101
    assert not peer.robot_receive(pack(value),2000,sent_ns=2001)

@pytest.mark.parametrize('mutation',['wrong_clock','expired','regressing_browser','unknown_nonce','boolean_time','extra_field'])
def test_unqualified_clock_confirmation_never_reaches_robot_owner(mutation):
    peer,channels=link();assert peer.robot_receive(pack(dict(kind='request',nonce='one',clock_epoch='browser-1',local_sent_ns=100)),1000,sent_ns=1001)
    value=dict(kind='confirm',nonce='one',clock_epoch='browser-1',browser_received_ns=200,browser_sent_ns=201)
    now=1100
    if mutation=='wrong_clock':value['clock_epoch']='retired'
    elif mutation=='expired':now=500_001_001
    elif mutation=='regressing_browser':value['browser_sent_ns']=199
    elif mutation=='unknown_nonce':value['nonce']='unknown'
    elif mutation=='boolean_time':value['browser_sent_ns']=True
    else:value['offset_ns']=0
    assert not peer.robot_receive(pack(value),now)
    with pytest.raises(Empty):channels['clock_proofs'].get_nowait()

def valid_feedback():
    return dict(schema='operator-feedback-v1',robot_id='robot',participant_id='operator',
        stamp=dict(session_epoch='session',grab_generation=0,stop_generation=2,config_hash='config',model_hash='model',scene_revision=0,calibration_revision=1),
        grab_generations=[3,4],clock_epoch='robot-clock',original_ns=2**60+123,label='Stopped',observation_sequence=7,stationary=[True,True])

def test_feedback_keeps_original_time_and_stopped_requires_actual_bilateral_rest():
    peer,channels=link();value=valid_feedback();raw=pack(value)
    assert peer.operator_feedback(raw) and channels['view_feedback'].get_nowait()==raw
    assert feedback(raw)['original_ns']==2**60+123
    value['stationary'][1]=False
    assert not peer.operator_feedback(pack(value))
    with pytest.raises(Empty):channels['view_feedback'].get_nowait()

@pytest.mark.parametrize('raw',[b'{}',b'[]',b'{"kind":"request","kind":"confirm"}',b'x'*4097])
def test_malformed_packets_do_not_enter_clock_lane(raw):
    peer,channels=link();assert not peer.robot_receive(raw,100)
    with pytest.raises(Empty):channels['clock_proofs'].get_nowait()
