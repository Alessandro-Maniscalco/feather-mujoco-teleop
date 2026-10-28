"""Owned local encoded-frame handoff, preserving original decoded evidence."""
from dataclasses import dataclass
from .rgb_digest import rgb_digest
import json
import struct

from .decoded_rgb import DecodedRgb,MAX_HEADER_BYTES,MAX_PNG_BYTES,SLOT_BYTES

PACKET_SLOT_BYTES=SLOT_BYTES+MAX_HEADER_BYTES+MAX_PNG_BYTES+65_536


@dataclass(frozen=True)
class EncodedRgb:
    frame: DecodedRgb
    packet_bytes: bytes
    encoding_ns: int

    def __post_init__(self):
        if type(self.frame) is not DecodedRgb:
            raise ValueError('original_decoded_frame_required')
        self.frame.__post_init__()
        data=self.packet_bytes
        if (type(data) is not bytes or not 8<len(data)<=8+MAX_HEADER_BYTES+MAX_PNG_BYTES or
                type(self.encoding_ns) is not int or not 0<=self.encoding_ns<1<<63):
            raise ValueError('bounded_encoded_rgb_required')
        magic,size=struct.unpack('>4sI',data[:8])
        if magic not in (b'RGB1',b'AVC1') or not 0<size<=MAX_HEADER_BYTES or 8+size>=len(data):
            raise ValueError('encoded_rgb_header')
        try:
            header=json.loads(data[8:8+size]);png=data[8+size:]
            if type(header)is not dict:raise ValueError('encoded_rgb_header')
            if magic==b'AVC1':
                from .avc_bridge import CODEC,nal_types,parameter_codecs
                rgb={'codec':CODEC,'format':'annexb','key':True,'timestamp':self.frame.capture.reference.frame_id,
                    'bytes':len(png),'sha256':rgb_digest(png),'upstream_rgba_sha256':rgb_digest(self.frame.pixels),
                    'bit_rate':16_000_000,'color':'bt709-srgb-limited'}
                if (type(header.get('rgb'))is not dict or type(header['rgb'].get('key'))is not bool or
                        any(type(header['rgb'].get(k))is not int for k in ('timestamp','bytes','bit_rate')) or
                        (self.frame.width,self.frame.height)!=(1280,400) or
                        not 0<=rgb['timestamp']<2**53 or not {5,7,8}<=nal_types(png)or parameter_codecs(png)!={CODEC}):
                    raise ValueError('encoded_avc_independent_raster_binding')
            else:rgb={'codec':'png','bytes':len(png),'sha256':rgb_digest(png),
                        'rgba_sha256':rgb_digest(self.frame.pixels)}
            if (type(header) is not dict or set(header)!={'version','frame','rgb','decoder'} or
                    type(header['version']) is not int or header['version']!=1 or header['frame']!=self.frame.metadata() or
                    header['rgb']!=rgb or
                    header['decoder']!={'clock_epoch':'operator-monotonic','decoded_ns':str(self.frame.decode_ns)}):
                raise ValueError('encoded_rgb_original_binding')
        except (KeyError,TypeError,json.JSONDecodeError,UnicodeDecodeError) as error:
            raise ValueError('encoded_rgb_header') from error

    def metadata(self):
        return self.frame.metadata()

    def packet(self):
        return self.packet_bytes

    def binding_payload(self):
        return {**self.frame.binding_payload(),'packet_sha256':rgb_digest(self.packet_bytes)}


@dataclass(frozen=True)
class EncodedRgbReceiver:
    channel: object

    def get_nowait(self):
        value=self.channel.get_nowait()
        if type(value) is not EncodedRgb:
            raise ValueError('typed_encoded_rgb_required')
        value.__post_init__()
        return value
