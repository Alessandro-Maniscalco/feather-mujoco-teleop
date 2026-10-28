"""Bounded exact-content SHA256 memoization, never time or permission.

Four immutable byte strings at most, each no larger than the existing RGB1
packet bound. Lookup uses Python byte equality after hashing. Metadata/source
and encoded bindings still validate on every call; only identical bytes reuse
an identical mathematical digest. Cache values grant no frame or lease.
"""
from functools import lru_cache
from hashlib import sha256 as _sha256

MAX_DIGEST_INPUT_BYTES=8+32768+1920*600*4+65536
DIGEST_CACHE_VALUES=4

@lru_cache(maxsize=DIGEST_CACHE_VALUES)
def _digest(data):
    return _sha256(data).hexdigest()

def rgb_digest(data):
    if type(data)is not bytes or len(data)>MAX_DIGEST_INPUT_BYTES:
        raise ValueError('bounded_immutable_rgb_digest_required')
    return _digest(data)
