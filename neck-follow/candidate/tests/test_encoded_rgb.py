"""Encoded local handoff retains original decoded bytes and cannot grant work."""
from dataclasses import replace
import json,pickle,struct
from queue import Empty
import pytest
from teleop_v2.audited_latest import AuditedLatestSlot
from teleop_v2.encoded_rgb import EncodedRgb,EncodedRgbReceiver,PACKET_SLOT_BYTES
from test_decoded_rgb import frame
from handoff_accounting import reconcile_endpoint


def packet(number=1,epoch='capture'):
    original=frame(number,epoch)
    return EncodedRgb(original,original.packet(),123)


def test_exact_decoded_originals_and_wire_bytes_survive_local_encoded_handoff():
    value=packet();slot=AuditedLatestSlot('view_packet','rgb-packet',PACKET_SLOT_BYTES)
    try:
        slot.put_nowait(value);seen=EncodedRgbReceiver(slot).get_nowait()
        assert seen==value and seen.packet()==value.frame.packet()
        assert seen.metadata()==value.frame.metadata()
        assert seen.frame.capture.source.original==1000 and seen.frame.decode_ns==10
        with pytest.raises(Empty):EncodedRgbReceiver(slot).get_nowait()
        evidence=reconcile_endpoint(slot.evidence(),'view_packet')
        assert evidence['publications']==evidence['copies']==1
        assert len(pickle.dumps(value))<PACKET_SLOT_BYTES
    finally:slot.close()


@pytest.mark.parametrize('fault',('type','oversize','png','original_pixels','original_source','decode_time',
    'frame_header','version_bool','negative_encoding','header_length','mutable_packet'))
def test_encoded_record_rejects_corrupt_or_relabelled_original_evidence(fault):
    value=packet();data=value.packet_bytes;size=struct.unpack('>I',data[4:8])[0]
    header=json.loads(data[8:8+size]);png=data[8+size:];changes={}
    if fault=='type':changes['frame']=object()
    elif fault=='oversize':changes['packet_bytes']=b'x'*(PACKET_SLOT_BYTES+1)
    elif fault=='png':changes['packet_bytes']=data[:-1]+bytes([data[-1]^1])
    elif fault=='original_pixels':changes['frame']=replace(value.frame,pixels=bytes(len(value.frame.pixels)))
    elif fault=='original_source':
        source=replace(value.frame.capture.source,original_ns=999)
        changes['frame']=replace(value.frame,capture=replace(value.frame.capture,source=source))
    elif fault=='decode_time':changes['frame']=replace(value.frame,decode_ns=11)
    elif fault=='negative_encoding':changes['encoding_ns']=-1
    elif fault=='header_length':changes['packet_bytes']=data[:4]+struct.pack('>I',32769)+data[8:]
    elif fault=='mutable_packet':changes['packet_bytes']=bytearray(data)
    else:
        if fault=='version_bool':header['version']=True
        else:header['frame']['capture']['reference']['frame_id']+=1
        encoded=json.dumps(header).encode();changes['packet_bytes']=data[:4]+struct.pack('>I',len(encoded))+encoded+png
    with pytest.raises(ValueError):replace(value,**changes)


def test_encoded_latest_replacements_and_epoch_retirement_require_original_identity_journals():
    slot=AuditedLatestSlot('view_packet','rgb-packet',PACKET_SLOT_BYTES)
    try:
        a,b,c=packet(),packet(2),packet(3,'new')
        slot.put_nowait(a);slot.put_nowait(b);assert slot.get_nowait()==b
        slot.put_nowait(replace(b,encoding_ns=999));slot.put_nowait(a)
        slot.put_nowait(c);assert slot.get_nowait()==c
        slot.put_nowait(packet(4))
        evidence=reconcile_endpoint(slot.evidence(),'view_packet')
        assert evidence['publications']==3 and evidence['copies']==2 and evidence['raw_overwrites']==1
        assert evidence['filtered']==dict(duplicate=1,out_of_order=1,retired_stream=1)
        receipt=slot.evidence();receipt['producer']['dropped']=1
        with pytest.raises(ValueError):reconcile_endpoint(receipt,'view_packet')
    finally:slot.close()
