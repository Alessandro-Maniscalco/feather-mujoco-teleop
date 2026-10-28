"""Small original-byte pose window; only its newest entry is an intent offer."""
import struct
from functools import lru_cache
from .transport import ParsedIntent,MAX_PACKET_BYTES
from .ingress_history import wire_identity

POLICY='original_browser_intent_window_v1'
MAGIC=b'TIW1'
MAX_SAMPLES=3
MAX_BYTES=5+MAX_SAMPLES*(2+MAX_PACKET_BYTES)
MAX_SPAN_NS=100_000_000
TOPIC='teleop.intent-window.v1'

def validate(rows):
    if type(rows) is not tuple or not 1<=len(rows)<=MAX_SAMPLES:
        raise ValueError('bounded_original_intent_window_required')
    last=None
    for row in rows:
        if type(row) is not ParsedIntent:raise ValueError('original_strict_intent_required')
        w=row.wire
        if last is not None and (wire_identity(last)!=wire_identity(w) or
                w.sequence<=last.sequence or w.source_time_ns<=last.source_time_ns):
            raise ValueError('original_window_identity_or_order')
        last=w
    if rows[-1].wire.source_time_ns-rows[0].wire.source_time_ns>MAX_SPAN_NS:
        raise ValueError('original_window_span')
    return rows

def encode(rows):
    validate(rows)
    return MAGIC+bytes([len(rows)])+b''.join(struct.pack('!H',len(p.raw))+p.raw for p in rows)

@lru_cache(maxsize=24)
def _parsed_original(raw):
    # Bytes and frozen tuple-only WireIntent values are immutable. This caches
    # syntax only; freshness, identity and authority remain owner decisions.
    return ParsedIntent(raw)

def decode(raw):
    if type(raw) is not bytes or not 5<=len(raw)<=MAX_BYTES or raw[:4]!=MAGIC:
        raise ValueError('original_window_envelope')
    count=raw[4]
    if not 1<=count<=MAX_SAMPLES:raise ValueError('original_window_count')
    rows=[];offset=5
    for _ in range(count):
        if offset+2>len(raw):raise ValueError('original_window_length')
        size=struct.unpack_from('!H',raw,offset)[0];offset+=2
        if not 1<=size<=MAX_PACKET_BYTES or offset+size>len(raw):raise ValueError('original_window_record')
        rows.append(_parsed_original(raw[offset:offset+size]));offset+=size
    if offset!=len(raw):raise ValueError('original_window_trailing_bytes')
    return validate(tuple(rows))

def newest(raw):
    return decode(raw)[-1] if type(raw) is bytes and raw.startswith(MAGIC) else ParsedIntent(raw)
