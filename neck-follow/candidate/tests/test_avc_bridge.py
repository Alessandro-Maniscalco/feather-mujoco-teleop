"""Independent decode, content/clock binding and audited latest replacements."""
from dataclasses import replace
import json,struct
import av
import numpy as np
import pytest
from teleop_v2.avc_bridge import IntraAvcEncoder,nal_types,parameter_codecs,CODEC
from teleop_v2.decoded_rgb import DecodedRgb
from teleop_v2.encoded_rgb import EncodedRgb,EncodedRgbReceiver,PACKET_SLOT_BYTES
from teleop_v2.audited_latest import AuditedLatestSlot
from teleop_v2.media import EyeGeometry
from test_decoded_rgb import frame
from handoff_accounting import reconcile_endpoint

def detailed(number=1):
    f=frame(number);eye=EyeGeometry(640,400,600.,600.,320.,200.)
    p=np.zeros((400,1280,4),np.uint8);p[:,:,3]=255
    p[:200,:640,:3]=[240,20,30];p[200:,:640,:3]=[20,230,30]
    p[:200,640:,:3]=[30,20,240];p[200:,640:,:3]=[220,220,220]
    return DecodedRgb(replace(f.capture,left=eye,right=eye),p.tobytes(),1280,400,f.decode_ns)

def test_independent_keyframes_survive_latest_drops_and_preserve_original_identity():
    e=IntraAvcEncoder();slot=AuditedLatestSlot('view_packet','rgb-packet',PACKET_SLOT_BYTES)
    try:
        values=[]
        for number in (1,7,93):
            f=detailed(number);value=EncodedRgb(f,e.encode(f),1);values.append(value);slot.put_nowait(value)
            data=value.packet();n=struct.unpack('>I',data[4:8])[0];head=json.loads(data[8:8+n]);payload=data[8+n:]
            assert {5,7,8}<=nal_types(payload)and head['rgb']['timestamp']==number
            assert parameter_codecs(payload)=={CODEC}and CODEC=='avc1.42c020'
            out=av.CodecContext.create('h264','r').decode(av.Packet(payload))
            assert len(out)==1 and out[0].width==1280 and out[0].height==400
            rgb=out[0].to_ndarray(format='rgba');original=np.frombuffer(f.pixels,np.uint8).reshape(400,1280,4)
            assert np.sqrt(np.mean((rgb[:,:,:3].astype(float)-original[:,:,:3])**2))<5
            assert head['frame']==f.metadata()and head['decoder']['decoded_ns']==str(f.decode_ns)
            assert 'rgba_sha256'not in head['rgb']  # Lossy output cannot claim the upstream pixel digest.
        assert EncodedRgbReceiver(slot).get_nowait()==values[-1]
        receipt=reconcile_endpoint(slot.evidence(),'view_packet')
        assert receipt['publications']==3 and receipt['copies']==1 and receipt['raw_overwrites']==2
    finally:slot.close()

@pytest.mark.parametrize('field',['codec','timestamp','key','color','bit_rate','source','hash','sets'])
def test_corrupt_or_relabelled_codec_capture_refuses(field):
    f=detailed();value=EncodedRgb(f,IntraAvcEncoder().encode(f),1);p=value.packet();n=struct.unpack('>I',p[4:8])[0]
    h=json.loads(p[8:8+n]);data=p[8+n:]
    if field=='source':h['frame']['capture']['source']['original_ns']='2'
    elif field=='hash':h['rgb']['sha256']='0'*64
    elif field=='sets':data=b'\x00\x00\x01\x65'+b'x'*30
    else:h['rgb'][field]={'codec':'avc1.64001f','timestamp':99,'key':False,'color':'other','bit_rate':1}[field]
    encoded=json.dumps(h).encode();p=b'AVC1'+struct.pack('>I',len(encoded))+encoded+data
    with pytest.raises(ValueError):replace(value,packet_bytes=p)

def test_undeclared_raster_and_nonexact_timestamp_refuse():
    with pytest.raises(ValueError):IntraAvcEncoder().encode(frame())

def test_encoder_declares_a_level_that_can_carry_its_bitrate():
    old=av.logging.get_level()
    try:
        av.logging.set_level(av.logging.INFO)
        with av.logging.Capture()as logs:IntraAvcEncoder().encode(detailed())
        assert not [l for l in logs if 'level limit'in l[2]],logs
    finally:av.logging.set_level(old)
