"""Strict prototype encoding; no runtime selection or authority is implied."""
from dataclasses import replace
import importlib.util
import math
import struct
from types import SimpleNamespace
from teleop_v2 import history_codec as production_codec

import numpy as np
import pytest

from teleop_v2.model import PROJECT
from teleop_v2.source_history import SourceHistory, estimate_rate
from test_source_history import sample

spec=importlib.util.spec_from_file_location("history_encoding_prototype",PROJECT/"qualification/history_encoding.py")
codec=importlib.util.module_from_spec(spec);spec.loader.exec_module(codec)


@pytest.fixture(autouse=True,params=('qualification','production'))
def actual_codec_variant(request,monkeypatch):
    if request.param=='production':
        combined=SimpleNamespace(**vars(codec))
        combined.encode_history=production_codec.encode_history
        combined.estimate_packed=production_codec.estimate_packed
        monkeypatch.setitem(globals(),'codec',combined)


def history():
    owner=SourceHistory()
    for sequence in range(8):
        intent=sample(sequence,1_000_000_000+sequence*10_000_000,position=(.1+sequence*.00004,-.2,.7))
        owner.observe(intent,intent.source.latest_ns+1)
    return owner.snapshot(),intent


def test_strict_numeric_history_roundtrip_preserves_rate_and_original_authority():
    snapshot,newest=history();packed=codec.encode_history(snapshot);decoded=codec.decode_history(packed,newest)
    assert len(packed[2])==8*codec.RECORD.size
    for old,new in zip(snapshot,decoded):
        assert (old[0].sequence,old[0].source,old[0].goal,old[1])==(new[0].sequence,new[0].source,new[0].goal,new[1])
    assert estimate_rate(snapshot,newest,newest.source.latest_ns+1)==estimate_rate(decoded,newest,newest.source.latest_ns+1)


def test_absent_original_time_is_preserved_without_fabricating_it():
    snapshot,newest=history()
    snapshot=tuple((replace(intent,source=replace(intent.source,original_ns=None)),admitted) for intent,admitted in snapshot)
    newest=snapshot[-1][0]
    decoded=codec.decode_history(codec.encode_history(snapshot),newest)
    assert all(intent.source.original_ns is None for intent,_ in decoded)
    assert estimate_rate(decoded,newest,newest.source.latest_ns+1)==estimate_rate(snapshot,newest,newest.source.latest_ns+1)


@pytest.mark.parametrize("mutation",["list","magic","rawtype","truncate","extra","oversize","empty","identity","identitytype"])
def test_malformed_envelope_rejects(mutation):
    snapshot,newest=history();packed=codec.encode_history(snapshot);magic,key,raw=packed
    if mutation=="list":packed=list(packed)
    elif mutation=="magic":packed=(b"THS99",key,raw)
    elif mutation=="rawtype":packed=(magic,key,bytearray(raw))
    elif mutation=="truncate":packed=(magic,key,raw[:-1])
    elif mutation=="extra":packed=(magic,key,raw+b"\0")
    elif mutation=="oversize":packed=(magic,key,raw+raw[:codec.RECORD.size])
    elif mutation=="empty":packed=(magic,key,b"")
    elif mutation=="identity":packed=(magic,("right",*key[1:]),raw)
    elif mutation=="identitytype":packed=(magic,list(key),raw)
    with pytest.raises((ValueError,TypeError)):
        codec.decode_history(packed,newest)


@pytest.mark.parametrize("index,value",[(0,-1),(1,-1),(2,-1),(3,-1),(4,-1),(5,-1),(6,2),(7,float("nan")),(8,float("inf")),(10,2.)])
def test_bad_record_numbers_reject(index,value):
    snapshot,newest=history();magic,key,raw=codec.encode_history(snapshot)
    row=list(codec.RECORD.unpack_from(raw));row[index]=value
    malformed=(magic,key,codec.RECORD.pack(*row)+raw[codec.RECORD.size:])
    with pytest.raises(ValueError):codec.decode_history(malformed,newest)


@pytest.mark.parametrize("mutation",["duplicate","reordered","overlap","expired","future_admission","identity"])
def test_valid_bytes_still_require_all_estimator_revalidation(mutation):
    snapshot,newest=history();now=newest.source.latest_ns+1
    if mutation=="duplicate":snapshot=(snapshot[0],snapshot[0],*snapshot[2:])
    elif mutation=="reordered":snapshot=(snapshot[1],snapshot[0],*snapshot[2:])
    elif mutation=="overlap":snapshot=(snapshot[0],(replace(snapshot[1][0],source=replace(snapshot[1][0].source,earliest_ns=snapshot[0][0].source.latest_ns)),snapshot[1][1]),*snapshot[2:])
    elif mutation=="expired":now=newest.source.earliest_ns+200_000_000
    elif mutation=="future_admission":snapshot=(*snapshot[:-1],(newest,now+1))
    elif mutation=="identity":
        snapshot=((replace(snapshot[0][0],participant_id="other"),snapshot[0][1]),*snapshot[1:])
        with pytest.raises(ValueError):codec.encode_history(snapshot)
        return
    decoded=codec.decode_history(codec.encode_history(snapshot),newest)
    rate=estimate_rate(decoded,newest,now)
    assert not rate.admitted and rate.linear==rate.angular==(0,0,0)


def test_primitive_tuple_alternative_preserves_rate_without_dataclass_trust():
    snapshot,newest=history()
    decoded=codec.decode_tuple_history(codec.encode_tuple_history(snapshot),newest)
    assert estimate_rate(snapshot,newest,newest.source.latest_ns+1)==estimate_rate(decoded,newest,newest.source.latest_ns+1)


def test_frozen_intent_is_not_sufficient_proof_for_zero_copy_validation_bypass():
    snapshot,newest=history()
    newest.__dict__['sequence']=-1
    with pytest.raises(ValueError):codec.encode_history(snapshot)
    with pytest.raises(ValueError):codec.encode_tuple_history(snapshot)


@pytest.mark.parametrize('mutation',['list','record_list','bool_integer','float_subclass','identity','count','original_flag'])
def test_tuple_alternative_rejects_mutable_or_typed_adversaries(mutation):
    snapshot,newest=history();magic,key,records=codec.encode_tuple_history(snapshot)
    if mutation=='list':records=list(records)
    elif mutation=='record_list':records=(list(records[0]),*records[1:])
    elif mutation=='bool_integer':records=((True,*records[0][1:]),*records[1:])
    elif mutation=='float_subclass':
        class Number(float):pass
        records=((*records[0][:7],Number(records[0][7]),*records[0][8:]),*records[1:])
    elif mutation=='identity':key=('other',*key[1:])
    elif mutation=='count':records=records+(records[0],)
    elif mutation=='original_flag':records=((*records[0][:6],2,*records[0][7:]),*records[1:])
    with pytest.raises(ValueError):codec.decode_tuple_history((magic,key,records),newest)


@pytest.mark.parametrize('kind',['packed','tuple'])
def test_last_full_intent_frame_binding_cannot_be_dropped(kind):
    snapshot,newest=history()
    newest=replace(newest,presented_frame=replace(newest.presented_frame,valid_until_ns=newest.presented_frame.valid_until_ns+1))
    encode,decode=(codec.encode_history,codec.decode_history) if kind=='packed' else (codec.encode_tuple_history,codec.decode_tuple_history)
    assert not estimate_rate(snapshot,newest,newest.source.latest_ns+1).admitted
    with pytest.raises(ValueError):decode(encode(snapshot),newest)


def test_direct_numeric_estimator_is_bit_exact_without_intent_reconstruction():
    snapshot,newest=history();now=newest.source.latest_ns+1
    assert codec.estimate_packed(codec.encode_history(snapshot),newest,now)==estimate_rate(snapshot,newest,now)


@pytest.mark.parametrize('mutation',['sequence','original','proof','admission','overlap','width','gap','span','last_pose','last_frame','absent_original','nan','unit_norm','rawtype','magic'])
def test_direct_numeric_estimator_revalidates_every_constraint(mutation):
    snapshot,newest=history();now=newest.source.latest_ns+1
    magic,key,raw=codec.encode_history(snapshot);rows=list(codec.RECORD.iter_unpack(raw))
    row=list(rows[1])
    if mutation=='sequence':row[0]=rows[0][0]
    elif mutation=='original':row[4]=rows[0][4]
    elif mutation=='proof':row[3]=row[5]
    elif mutation=='admission':row[5]=now+1
    elif mutation=='overlap':row[1]=rows[0][2]
    elif mutation=='width':row[1]=row[2]-2_000_001
    elif mutation=='gap':row[1]+=60_000_000;row[2]+=60_000_000;row[5]+=60_000_000
    elif mutation=='span':
        row=list(rows[0]);row[1]-=100_000_000;row[2]-=100_000_000;row[5]-=100_000_000;rows[0]=tuple(row);row=list(rows[1])
    elif mutation=='last_pose':
        last=list(rows[-1]);last[7]+=.001;rows[-1]=tuple(last)
    elif mutation=='last_frame':newest=replace(newest,presented_frame=replace(newest.presented_frame,valid_until_ns=newest.presented_frame.valid_until_ns+1))
    elif mutation=='absent_original':row[6]=0
    elif mutation=='nan':row[7]=float('nan')
    elif mutation=='unit_norm':row[10]=2.
    elif mutation=='magic':magic=b'bad'
    rows[1]=tuple(row);raw=b''.join(codec.RECORD.pack(*r) for r in rows)
    if mutation=='rawtype':raw=bytearray(raw)
    actual=codec.estimate_packed((magic,key,raw),newest,now)
    assert not actual.admitted and actual.linear==actual.angular==(0,0,0)
    assert actual.expiry_ns==newest.source.earliest_ns+200_000_000


def test_direct_numeric_parity_across_large_clock_origins_rotations_caps_and_warmup():
    import pinocchio as pin
    random=np.random.default_rng(417)
    for case in range(80):
        owner=SourceHistory();origin=4_000_000_000_000_000_000 if case%2 else 1_000_000_000
        linear=random.normal(size=3)*(.2 if case%3 else .003)
        angular=random.normal(size=3)*(.4 if case%3 else .02)
        for sequence in range(1+case%8):
            dt=sequence*10_000_000
            newest=sample(sequence,origin+dt,width=500_000,position=tuple(linear*dt/1e9),rotation=pin.exp3(angular*dt/1e9))
            if case%4==0:newest=replace(newest,source=replace(newest.source,original_ns=None))
            owner.observe(newest,newest.source.latest_ns+1)
        history=owner.snapshot();now=newest.source.latest_ns+1
        assert codec.estimate_packed(codec.encode_history(history),newest,now)==estimate_rate(history,newest,now)


@pytest.mark.parametrize('field,value',[(1,True),(3,1_070_000_000.0)])
def test_latest_frame_binding_retains_exact_primitive_types(field,value):
    snapshot,newest=history()
    newest=replace(newest,presented_frame=replace(newest.presented_frame,reference=replace(newest.presented_frame.reference,frame_id=1)))
    snapshot=(*snapshot[:-1],(newest,snapshot[-1][1]))
    magic,(identity,binding),raw=codec.encode_history(snapshot)
    binding=list(binding);binding[field]=value
    envelope=(magic,(identity,tuple(binding)),raw)
    with pytest.raises(ValueError):codec.decode_history(envelope,newest)
    assert not codec.estimate_packed(envelope,newest,newest.source.latest_ns+1).admitted


@pytest.mark.parametrize('mutation',['sequence_float','source_float','stamp_bool','position_list','goal_subclass'])
def test_worker_newest_requires_exact_types_not_numeric_equality(mutation):
    snapshot,newest=history();packet=codec.encode_history(snapshot);now=newest.source.latest_ns+1
    if mutation=='sequence_float':newest.__dict__['sequence']=float(newest.sequence)
    elif mutation=='source_float':newest.source.__dict__['earliest_ns']=float(newest.source.earliest_ns)
    elif mutation=='stamp_bool':newest.stamp.__dict__['grab_generation']=True
    elif mutation=='position_list':newest.goal.__dict__['position']=list(newest.goal.position)
    elif mutation=='goal_subclass':
        class Child(type(newest.goal)):pass
        newest.__dict__['goal']=Child(newest.goal.position,newest.goal.orientation)
    assert not codec.estimate_packed(packet,newest,now).admitted
