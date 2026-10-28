"""Detail profiles preserve camera rays and exact decoded stereo identity."""
from dataclasses import replace
from types import SimpleNamespace
from io import BytesIO
from PIL import Image
import numpy as np
import pytest
from teleop_v2.model import SimulationProfile,PROJECT
from teleop_v2.rendering import stereo_for_profile,video_bitrate_for_profile
from teleop_v2.decoded_rgb import DecodedRgb,MAX_PIXELS
from teleop_v2.domain import FrameReference
from test_decoded_rgb import frame

@pytest.mark.parametrize('width,bitrate',[(640,8_000_000),(960,12_000_000)])
def test_detail_projection_and_lossless_pixel_binding(width,bitrate):
 old=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json')
 profile=SimulationProfile.load(PROJECT/f'profiles/normal-teleop-zed-rgb{width}-prospective.json')
 low=stereo_for_profile(old);high=stereo_for_profile(profile)
 assert high.width==width and high.height==width*5//8 and video_bitrate_for_profile(profile)==bitrate
 assert high.baseline_m==low.baseline_m and high.identity!=low.identity
 for side in('left','right'):
  a,b=low.eye(side),high.eye(side)
  for field,dimension in(('fx','width'),('cx','width'),('fy','height'),('cy','height')):
   assert getattr(a,field)/getattr(a,dimension)==pytest.approx(getattr(b,field)/getattr(b,dimension))
 f=frame();c=replace(f.capture,left=high.eye('left'),right=high.eye('right'),reference=FrameReference('detail',1,high.identity))
 a=np.indices((high.height,2*width)).sum(axis=0)%2
 pixels=np.empty((high.height,2*width,4),dtype=np.uint8);pixels[:,:,:3]=(a*255)[:,:,None];pixels[:,:,3]=255;pixels[:,width:,1]=73
 d=DecodedRgb(c,pixels.tobytes(),2*width,high.height,f.decode_ns);packet=d.packet()
 import struct,json
 n=struct.unpack('>4sI',packet[:8])[1];header=json.loads(packet[8:8+n]);image=Image.open(BytesIO(packet[8+n:]))
 assert image.tobytes()==pixels.tobytes()and header['frame']['capture']['source']==f.metadata()['capture']['source']
 assert header['frame']['raster']=={'width':2*width,'height':high.height}
 assert MAX_PIXELS==1920*600

def test_unknown_quality_does_not_silently_change_raster():
 p=SimpleNamespace(raw={'operator_media_quality':'unqualified'})
 with pytest.raises(ValueError):stereo_for_profile(p)
 with pytest.raises(ValueError):video_bitrate_for_profile(p)
