from dataclasses import replace
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
from queue import Empty
import struct
import sys

from PIL import Image
import pytest

from teleop_v2.audited_latest import AuditedLatestSlot
from teleop_v2.decoded_rgb import DecodedRgb,DecodedRgbReceiver,SLOT_BYTES
from teleop_v2.domain import FrameReference,SourceTime
from teleop_v2.media import Capture,EyeGeometry

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from handoff_accounting import reconcile_endpoint

def frame(number=1,epoch='capture',source=None):
    left=(1.,0.,0.,-.032,0.,1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.)
    right=list(left);right[3]=.032
    time=number*1000 if source is None else source
    capture=Capture(FrameReference(epoch,number,'profile'),SourceTime('remote-robot',time,time,time+10000,time),
        'model','measured-camera',EyeGeometry(32,24,30.,31.,17.,12.),EyeGeometry(32,24,30.,31.,15.,13.),left,tuple(right))
    pixels=bytes([number%256,70,200,255])*(64*24)
    return DecodedRgb(capture,pixels,64,24,10)

def test_lossless_packet_binds_actual_decoded_rgba_geometry_and_remote_original_time():
    f=frame(source=10**16);packet=f.packet();magic,size=struct.unpack('>4sI',packet[:8]);header=json.loads(packet[8:8+size]);png=packet[8+size:]
    assert magic==b'RGB1' and header['frame']==f.metadata()
    assert header['frame']['capture']['source']=={'clock_epoch':'remote-robot','original_ns':str(10**16)}
    assert header['decoder']=={'clock_epoch':'operator-monotonic','decoded_ns':'10'}
    assert sha256(png).hexdigest()==header['rgb']['sha256']
    assert Image.open(BytesIO(png)).convert('RGBA').tobytes()==f.pixels
    assert sha256(f.pixels).hexdigest()==header['rgb']['rgba_sha256']
    assert set(header['frame'])=={'schema','capture','raster'}  # No depth or simulator scene.

@pytest.mark.parametrize('changes',[
    {'pixels':bytearray(64*24*4)}, {'pixels':b'x'}, {'width':63}, {'height':25},
    {'width':True}, {'decode_ns':True}, {'decode_ns':-1}, {'decode_ns':1<<63},
    {'capture':object()},
])
def test_invalid_decoded_frames_refuse_before_publication(changes):
    with pytest.raises(ValueError):replace(frame(),**changes)

@pytest.mark.parametrize('field,value',[
    ('left_world',list(frame().capture.left_world)),
    ('right_world',list(frame().capture.right_world)),
    ('wrists_world',[]),
])
def test_mutable_capture_containers_are_not_retained(field,value):
    with pytest.raises(ValueError):replace(frame(),capture=replace(frame().capture,**{field:value}))

def test_latest_rgb_replacement_preserves_original_identity_and_full_binding_evidence():
    slot=AuditedLatestSlot('view_rgb','rgb-frame',SLOT_BYTES)
    try:
        a,b=frame(),frame(2);slot.put_nowait(a);slot.put_nowait(b)
        assert DecodedRgbReceiver(slot).get_nowait()==b
        with pytest.raises(Empty):slot.get_nowait()
        receipt=slot.evidence();r=reconcile_endpoint(receipt,'view_rgb')
        assert r['publications']==2 and r['copies']==1 and r['raw_overwrites']==1
        assert r['replacement_edges'][0]['old']['original_ns']==a.capture.source.original
        assert r['replacement_edges'][0]['new']['original_ns']==b.capture.source.original
        payload=[r for r in receipt['producer']['rows'] if r[0]=='offer'][1][-1]
        assert payload['metadata']==b.metadata() and payload['rgba_sha256']==sha256(b.pixels).hexdigest()
    finally:slot.close()

def test_valid_full_capture_geometry_fits_a_complete_original_rgb_journal_record():
    import math
    f=frame(source=2**60+12345)
    from teleop_v2.mapping import quaternion_matrix
    q=(.1234567890123456,.2345678901234567,.3456789012345678,.8765432109876543)
    norm=math.sqrt(sum(x*x for x in q));matrix=quaternion_matrix(tuple(x/norm for x in q))
    R=tuple(matrix.ravel())
    left=tuple(x for row in range(3) for x in (*matrix[row],(.1234567890123456,.2345678901234567,.3456789012345678)[row]))+(0.,0.,0.,1.)
    right=list(left)
    for row in range(3):right[row*4+3]+=.064*matrix[row,0]
    capture=replace(f.capture,model_hash='m'*128,mount_hash='c'*128,
        source=replace(f.capture.source,clock_epoch='r'*128),
        reference=FrameReference('native-'+'a'*121,123456,'p'*128),left_world=left,right_world=tuple(right),
        left=EyeGeometry(32,24,30.123456789012345,31.23456789012345,17.34567890123456,12.45678901234567),
        right=EyeGeometry(32,24,30.123456789012345,31.23456789012345,15.34567890123456,13.45678901234567),
        wrists_world=tuple((side,(.4567890123456789,.567890123456789,.67890123456789),R) for side in ('left','right')))
    f=replace(f,capture=capture);slot=AuditedLatestSlot('view_rgb','rgb-frame',SLOT_BYTES)
    try:
        slot.put_nowait(f);assert DecodedRgbReceiver(slot).get_nowait()==f
        evidence=slot.evidence();assert evidence['producer']['dropped']==0
        result=reconcile_endpoint(evidence,'view_rgb');assert result['publications']==result['copies']==1
    finally:slot.close()

def test_epoch_retirement_out_of_order_and_content_conflict_do_not_replace_current_pixels():
    slot=AuditedLatestSlot('view_rgb','rgb-frame',SLOT_BYTES)
    try:
        a,b=frame(),frame(2,epoch='new');slot.put_nowait(a);slot.get_nowait();slot.put_nowait(b)
        slot.put_nowait(a);slot.put_nowait(frame(1,epoch='new'))
        slot.put_nowait(replace(b,pixels=bytes([255,0,0,255])*(64*24)))
        assert slot.get_nowait()==b
        dispositions=[r[7] for r in slot.evidence()['producer']['rows'] if r[0]=='offer']
        assert dispositions==['published','published','retired_stream','out_of_order','identity_conflict']
        with pytest.raises(ValueError,match='original_order_or_content_conflict'):reconcile_endpoint(slot.evidence(),'view_rgb')
    finally:slot.close()

@pytest.mark.parametrize('field',['pixels','capture','decode_ns'])
def test_corrupt_shared_frame_rejects_before_returning_pixels(field):
    slot=AuditedLatestSlot('view_rgb','rgb-frame',SLOT_BYTES)
    try:
        slot.put_nowait(frame())
        # Deliberate corruption after publication, preserving envelope identity.
        import pickle
        from teleop_v2.shared_slot import HEADER_BYTES
        length=slot._load(8);data=list(pickle.loads(bytes(slot._memory.buf[HEADER_BYTES:HEADER_BYTES+length])))
        value=data[-1]
        data[-1]=replace(value,**{'pixels':bytes([9,8,7,255])*(64*24)} if field=='pixels' else
            {'capture':replace(value.capture,mount_hash='commanded-camera')} if field=='capture' else {'decode_ns':11})
        encoded=pickle.dumps(tuple(data),protocol=5);slot._memory.buf[HEADER_BYTES:HEADER_BYTES+len(encoded)]=encoded;slot._store(8,len(encoded))
        with pytest.raises(ValueError,match='notice_original_identity_changed'):slot.get_nowait()
    finally:slot.close()
