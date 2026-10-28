"""Optional all-intra operator bridge; never imported by the plant owner.

Every packet is independently decodable Annex B with SPS/PPS/IDR. Codec PTS
is an exact frame identity, not a new capture clock. Lossy output is explicitly
identified; upstream RGBA evidence is not a hash of browser-decoded pixels.
"""
from fractions import Fraction
import struct

from .decoded_rgb import canonical
from .rgb_digest import rgb_digest

POLICY = 'annexb_intra_h264_16m_v1'
CODEC = 'avc1.42c020'


def nal_types(data):
    import re
    starts=list(re.finditer(b'\x00\x00(?:\x00)?\x01',data))
    return {data[m.end()] & 31 for m in starts if m.end()<len(data)}


def parameter_codecs(data):
    import re
    return {'avc1.'+data[m.end()+1:m.end()+4].hex()
        for m in re.finditer(b'\x00\x00(?:\x00)?\x01',data)
        if m.end()+4<=len(data)and data[m.end()]&31==7}


class IntraAvcEncoder:
    def __init__(self):
        self.context=None

    def encode(self, frame):
        import av
        import numpy as np
        from av.video.reformatter import VideoReformatter
        frame.__post_init__()
        if (frame.width,frame.height)!=(1280,400):
            raise ValueError('avc_declared_raster_required')
        identity=frame.capture.reference.frame_id
        if not 0<=identity<2**53:
            raise ValueError('avc_exact_codec_timestamp_required')
        if self.context is None:
            c=av.CodecContext.create('libx264','w')
            c.width,c.height=frame.width,frame.height
            c.pix_fmt='yuv420p';c.time_base=Fraction(3,100);c.framerate=Fraction(100,3)
            c.gop_size=1;c.max_b_frames=0;c.thread_count=1;c.bit_rate=16_000_000
            c.color_range=1;c.colorspace=1;c.color_primaries=1;c.color_trc=13
            c.options={'preset':'ultrafast','tune':'zerolatency','profile':'baseline','level':'3.2',
                'x264-params':'keyint=1:min-keyint=1:scenecut=0:repeat-headers=1:annexb=1:vbv-maxrate=16000:vbv-bufsize=16000'}
            c.open();self.context=c;self.reformatter=VideoReformatter()
        pixels=np.frombuffer(frame.pixels,np.uint8).reshape(frame.height,frame.width,4)
        raw=av.VideoFrame.from_ndarray(pixels,format='rgba')
        yuv=self.reformatter.reformat(raw,format='yuv420p',src_colorspace='ITU709',dst_colorspace='ITU709',
            src_color_range='JPEG',dst_color_range='MPEG',threads=1)
        yuv.pts=identity;yuv.time_base=self.context.time_base
        packets=self.context.encode(yuv)
        if len(packets)!=1 or not packets[0].is_keyframe or packets[0].pts!=identity:
            raise ValueError('avc_independent_identity_packet_required')
        data=bytes(packets[0])
        if not {5,7,8}<=nal_types(data)or parameter_codecs(data)!={CODEC}:
            raise ValueError('avc_independent_parameter_sets_required')
        header=canonical({'version':1,'frame':frame.metadata(),
            'rgb':{'codec':CODEC,'format':'annexb','key':True,'timestamp':identity,
                'bytes':len(data),'sha256':rgb_digest(data),'upstream_rgba_sha256':rgb_digest(frame.pixels),
                'bit_rate':16_000_000,'color':'bt709-srgb-limited'},
            'decoder':{'clock_epoch':'operator-monotonic','decoded_ns':str(frame.decode_ns)}})
        return struct.pack('>4sI',b'AVC1',len(header))+header+data
