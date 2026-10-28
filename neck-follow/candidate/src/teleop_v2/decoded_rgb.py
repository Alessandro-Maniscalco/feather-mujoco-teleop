"""Exact decoded RGB/capture handoff to a separate operator view owner.

RGBA bytes are copied once from the native decoder event. No current head,
commanded pose, decoder receipt clock or PNG encoding can change capture time.
External packets are bounded JSON plus PNG; pickle stays owned-process IPC.
"""
from dataclasses import asdict, dataclass
from .rgb_digest import rgb_digest
from io import BytesIO
import json
import struct
import zlib

from .domain import FrameReference, SourceTime
from .media import Capture, EyeGeometry

MAX_PIXELS = 1920 * 600  # Bounded stereo960 profile; each capture still binds its exact raster.
MAX_RGBA_BYTES = MAX_PIXELS * 4
SLOT_BYTES = MAX_RGBA_BYTES + 65_536
MAX_HEADER_BYTES = 32_768
MAX_PNG_BYTES = MAX_RGBA_BYTES + 65_536
BROAD_APPROVAL_SHA256 = "60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef"


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def capture_wire(capture):
    """Only source-clock identity/time crosses the operator network boundary."""
    value = asdict(capture)
    value['source'] = {'clock_epoch': capture.source.clock_epoch,
                       'original_ns': str(capture.source.original)}
    return json.loads(canonical(value))


@dataclass(frozen=True)
class DecodedRgb:
    capture: Capture
    pixels: bytes
    width: int
    height: int
    decode_ns: int

    def __post_init__(self):
        c = self.capture
        if (type(c) is not Capture or type(c.reference) is not FrameReference or
                type(c.source) is not SourceTime or type(c.left) is not EyeGeometry or
                type(c.right) is not EyeGeometry):
            raise ValueError('typed_decoded_capture_required')
        # Revalidate trusted IPC deserialization and retain immutable containers.
        FrameReference(c.reference.epoch, c.reference.frame_id, c.reference.profile_hash)
        SourceTime(c.source.clock_epoch, c.source.earliest_ns, c.source.latest_ns,
                   c.source.proof_expires_ns, c.source.original_ns)
        for eye in (c.left, c.right):
            EyeGeometry(**asdict(eye))
        if (type(c.left_world) is not tuple or type(c.right_world) is not tuple or
                type(c.wrists_world) is not tuple or any(type(row) is not tuple or
                    len(row) != 3 or type(row[1]) is not tuple or type(row[2]) is not tuple
                    for row in c.wrists_world)):
            raise ValueError('immutable_decoded_geometry_required')
        Capture(**{field: getattr(c, field) for field in c.__dataclass_fields__})
        if (type(self.width) is not int or type(self.height) is not int or
                self.width != c.left.width + c.right.width or
                c.left.width != c.right.width or
                self.height != c.left.height or self.height != c.right.height or
                not 0 < self.width * self.height <= MAX_PIXELS or
                type(self.pixels) is not bytes or len(self.pixels) != self.width * self.height * 4):
            raise ValueError('decoded_rgba_raster_or_size')
        # Capture and decode may use different host clock origins. This time is
        # diagnostic only; bounded clock proof supplies source-age admission.
        if type(self.decode_ns) is not int or not 0 <= self.decode_ns < 1 << 63:
            raise ValueError('decoded_capture_time')

    def metadata(self):
        return {'schema': 'stereo-rgb-v1', 'capture': capture_wire(self.capture),
                'raster': {'width': self.width, 'height': self.height}}

    def binding_payload(self):
        return {'metadata': self.metadata(), 'rgba_sha256': rgb_digest(self.pixels),
                'decode_ns': self.decode_ns}

    def packet(self,*,png_policy='adaptive_v1'):
        """Lossless operator-side browser delivery; never call from plant owner."""
        if png_policy=='unfiltered_v1':
            # Filter0 stores each exact RGBA row without Pillow's per-row
            # adaptive-filter search. Level1 deflate and CRC remain standard
            # PNG; the browser still verifies both encoded and decoded hashes.
            import numpy as np
            rows=np.empty((self.height,1+self.width*4),dtype=np.uint8)
            rows[:,0]=0;rows[:,1:]=np.frombuffer(self.pixels,np.uint8).reshape(self.height,self.width*4)
            def chunk(kind,data):
                return struct.pack('>I',len(data))+kind+data+struct.pack('>I',zlib.crc32(kind+data))
            png=(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',self.width,self.height,8,6,0,0,0))+
                chunk(b'IDAT',zlib.compress(rows.tobytes(),1))+chunk(b'IEND',b''))
        elif png_policy=='adaptive_v1':
            from PIL import Image
            stream = BytesIO()
            Image.frombytes('RGBA', (self.width, self.height), self.pixels).save(stream, format='PNG', compress_level=1)
            png = stream.getvalue()
        else:raise ValueError('explicit_png_encoding_policy_required')
        if not 0 < len(png) <= MAX_PNG_BYTES:
            raise ValueError('encoded_rgb_packet_capacity')
        header = canonical({'version': 1, 'frame': self.metadata(),
            'rgb': {'codec': 'png', 'bytes': len(png), 'sha256': rgb_digest(png),
                    'rgba_sha256': rgb_digest(self.pixels)},
            'decoder': {'clock_epoch': 'operator-monotonic', 'decoded_ns': str(self.decode_ns)}})
        if not 0 < len(header) <= MAX_HEADER_BYTES:
            raise ValueError('rgb_metadata_capacity')
        return struct.pack('>4sI', b'RGB1', len(header)) + header + png


@dataclass(frozen=True)
class DecodedRgbReceiver:
    """Exactly one operator reader. The executor must not consume this slot."""
    channel: object

    def get_nowait(self):
        frame = self.channel.get_nowait()
        if type(frame) is not DecodedRgb:
            raise ValueError('typed_decoded_rgb_required')
        frame.__post_init__()
        return frame
