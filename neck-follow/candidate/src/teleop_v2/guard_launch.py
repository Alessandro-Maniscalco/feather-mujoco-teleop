"""Explicit cold-load pins for optional native stopping algebra; no hot-path I/O."""
from pathlib import Path
import hashlib,re

def validated_kernel_pin(pin):
    if(type(pin)is not dict or set(pin)!={"identity","artifacts"}or
            type(pin["identity"])is not str or re.fullmatch("[0-9a-f]{64}",pin["identity"])is None or
            type(pin["artifacts"])is not dict or len(pin["artifacts"])!=4):
        raise ValueError("exact_native_stopping_pin_required")
    artifacts={}
    for name,expected in pin["artifacts"].items():
        if(type(name)is not str or not name or type(expected)is not str or
                re.fullmatch("[0-9a-f]{64}",expected)is None):raise ValueError("native_stopping_artifact_pin")
        path=Path(name).resolve()
        if path.stat().st_size>4*1024**2 or hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            raise ValueError("native_stopping_artifact_bytes")
        if str(path)in artifacts:raise ValueError("duplicate_native_stopping_artifact")
        artifacts[str(path)]=expected
    paths=[Path(p)for p in artifacts]
    if(sum(p.suffix==".so"for p in paths)!=1 or
            sum(p.name=="native_stopping_reserve.py"for p in paths)!=1 or
            sum(p.name=="stopping_reserve_kernel.c"for p in paths)!=1 or
            sum(p.suffix==".json"for p in paths)!=1):
        raise ValueError("complete_native_stopping_artifacts_required")
    return dict(identity=pin["identity"],artifacts=artifacts)

def load_stopping_kernel(pin):
    if pin is None:return None
    selected=validated_kernel_pin(pin)
    from . import native_stopping_reserve as module
    if str(Path(module.__file__).resolve())not in selected["artifacts"]:
        raise ValueError("executed_stopping_wrapper_not_pinned")
    binary=next(Path(p)for p in selected["artifacts"]if Path(p).suffix==".so")
    source=next(Path(p)for p in selected["artifacts"]if Path(p).name=="stopping_reserve_kernel.c")
    kernel=module.NativeStoppingKernel(binary,selected["artifacts"][str(binary)],
        expected_source_sha256=selected["artifacts"][str(source)])
    if kernel.identity!=selected["identity"]:raise ValueError("native_stopping_kernel_identity")
    return kernel
