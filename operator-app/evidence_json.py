"""Lossless JSON representation for owned terminal evidence, never wire input."""
from dataclasses import asdict, is_dataclass

def json_value(value):
    if is_dataclass(value):
        return asdict(value)
    if type(value) is bytes:
        return {'__teleop_evidence_bytes_hex__': value.hex()}
    import numpy as np
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError('unsupported evidence value: ' + type(value).__name__)
