"""Stdlib-only lookup of source-pinned qualified static proof originals."""
from pathlib import Path
import hashlib,json
PROJECT=Path(__file__).resolve().parents[2]
REGISTRY=PROJECT/'profiles/neck-static-artifacts.json'
ARTIFACTS=PROJECT/'qualification/neck-static-artifacts'
LIMIT=65536

def read_registry(path=REGISTRY):
    path=Path(path)
    if path.is_symlink():raise ValueError('registered_static_registry_required')
    with path.open('rb')as file:raw=file.read(LIMIT+1)
    if len(raw)>LIMIT:raise ValueError('bounded_static_registry_required')
    value=json.loads(raw)
    if set(value)!= {'schema','artifacts'}or value['schema']!='qualified-static-neck-registry-v1':raise ValueError('static_registry_schema')
    return value,hashlib.sha256(raw).hexdigest()

def entry(value):
    if (set(value)!= {'model','name','sha256'}or type(value['sha256'])is not str or len(value['sha256'])!=64
            or any(c not in '0123456789abcdef'for c in value['sha256'])or value['name']!=value['sha256']+'.json'):
        raise ValueError('registered_static_artifact_binding')
    return dict(value)

def selected_artifact(profile_raw,*,registry=REGISTRY,artifacts=ARTIFACTS):
    value,sha=read_registry(registry)
    key=hashlib.sha256(json.dumps(profile_raw,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    record=entry(value['artifacts'][key])
    return record['model'],Path(artifacts)/record['name'],record['sha256'],sha
