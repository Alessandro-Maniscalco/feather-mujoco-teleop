"""Independent Pillow oracle on all colors/alpha and incompressible detail."""
from dataclasses import replace
from io import BytesIO
import hashlib,json,struct
import numpy as np
import pytest
from PIL import Image
from test_decoded_rgb import frame
from teleop_v2.decoded_rgb import DecodedRgb
from teleop_v2.domain import FrameReference
from teleop_v2.rendering import StereoProfile

@pytest.mark.parametrize('kind',['random_rgba','opaque','checker','transparent'])
@pytest.mark.parametrize('size',[(32,24),(640,400),(960,600)])
def test_unfiltered_png_keeps_every_pixel_alpha_capture_and_packet_bound(kind,size):
 w,h=size;p=StereoProfile(w,h,w,h,left_crop=(0,0),right_crop=(0,0));f=frame();c=replace(f.capture,left=p.eye('left'),right=p.eye('right'),reference=FrameReference('pixels',1,p.identity))
 pixels=np.random.default_rng(20261020).integers(0,256,(h,w*2,4),dtype=np.uint8)
 if kind=='opaque':pixels[:,:,3]=255
 if kind=='checker':pixels[:,:,:3]=(np.indices((h,w*2)).sum(axis=0)%2*255)[:,:,None];pixels[:,:,3]=255
 if kind=='transparent':pixels[:,:,3]=0
 d=DecodedRgb(c,pixels.tobytes(),w*2,h,123);packet=d.packet(png_policy='unfiltered_v1');n=struct.unpack('>4sI',packet[:8])[1];header=json.loads(packet[8:8+n]);png=packet[8+n:]
 assert Image.open(BytesIO(png)).convert('RGBA').tobytes()==d.pixels
 assert header['frame']==d.metadata()and header['decoder']['decoded_ns']=='123'
 assert header['rgb']['sha256']==hashlib.sha256(png).hexdigest()
 assert header['rgb']['rgba_sha256']==hashlib.sha256(d.pixels).hexdigest()
 from teleop_v2.encoded_rgb import EncodedRgb
 assert EncodedRgb(d,packet,1).packet()==packet

def test_unqualified_policy_refuses():
 with pytest.raises(ValueError):frame().packet(png_policy='unqualified')
