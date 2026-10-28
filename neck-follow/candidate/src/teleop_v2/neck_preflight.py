"""Registered immutable static-neck mathematics; no path or clock authority."""
from dataclasses import dataclass
from pathlib import Path
import hashlib,json,math,sys
import mujoco
import numpy as np
from .model import PROJECT
from .neck_catalog import read_registry,entry as _entry,selected_artifact as _selected_artifact

POLICY='qualified_static_neck_artifact_v1'
REGISTRY=PROJECT/'profiles/neck-static-artifacts.json'
ARTIFACTS=PROJECT/'qualification/neck-static-artifacts'
LIMIT=65536


def canonical(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def digest(value):return hashlib.sha256(value).hexdigest()
def file_digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb')as file:
        for block in iter(lambda:file.read(1<<20),b''):h.update(block)
    return h.hexdigest()


def dependency_files(manifest):
    roots=[Path(p).resolve()for p in manifest['package_roots']]
    executable={str(Path(sys.executable).absolute()),str(Path(sys.executable).resolve())}
    files={name:value for name,value in manifest['files'].items()
        if name in executable or any(Path(name).is_relative_to(root)for root in roots)}
    if not files:raise ValueError('full_original_installed_dependency_manifest_required')
    return files


def dependency_key(manifest):
    return digest(canonical(dict(files=dependency_files(manifest),python=manifest['python'],packages=manifest['packages'])))


def proof_code_key():
    # Registry/data are intentionally excluded from their own mathematical
    # fingerprint. They remain in the full source/launch manifest. All proof
    # implementation source, including this reader and native source, binds.
    files={str(p.relative_to(PROJECT)):file_digest(p)for p in sorted((PROJECT/'src').rglob('*'))
        if p.is_file()and p.suffix in('.py','.cpp','.h')and '__pycache__'not in p.parts}
    return digest(canonical(files))


def context(geometry,initial,installed_key):
    model=geometry.full_model
    if geometry.native is None:raise ValueError('native_static_proof_required')
    size=mujoco.mj_sizeModel(model.mj)
    if not 0<size<=512*1024**2:raise ValueError('bounded_compiled_static_model_required')
    buffer=np.empty(size,dtype=np.uint8);mujoco.mj_saveModel(model.mj,buffer=buffer)
    libraries=sorted(Path(mujoco.__file__).parent.glob('libmujoco.so*'))
    if len(libraries)!=1:raise ValueError('exact_static_mujoco_library_required')
    arrays={name:dict(sha256=digest(np.ascontiguousarray(value).tobytes()),shape=list(np.shape(value)),dtype=np.asarray(value).dtype.str)for name,value in dict(
        origin=np.asarray(initial,dtype=np.float64),centre=geometry.policy.centre,radius=geometry.policy.radius,
        a=geometry.a,b=geometry.b,clearances=geometry.clearances,error=geometry.scene_error,levers=geometry.levers,
        qids=geometry.qids,dofs=geometry.dofs).items()}
    return dict(model=model.identity,profile=digest(canonical(model.profile.raw)),compiled_model=digest(buffer),
        arrays=arrays,proof_code=proof_code_key(),native=file_digest(geometry.native.path),
        mujoco=file_digest(libraries[0]),installed_dependencies=installed_key)


def _registry():
    return read_registry(REGISTRY)


def registry_entry(model_identity):
    value,sha=_registry();entries=[entry for entry in value['artifacts'].values()if entry.get('model')==model_identity]
    if len(entries)!=1:raise ValueError('unique_registered_static_model_required')
    return _entry(entries[0]),sha


def selected_artifact(profile_raw):
    return _selected_artifact(profile_raw,registry=REGISTRY,artifacts=ARTIFACTS)


def reference_for_profile(profile_raw,manifest):
    model,_,_,_=selected_artifact(profile_raw)
    return reference(model,manifest)


@dataclass(frozen=True)
class StaticNeckReference:
    model_identity:str
    artifact_sha256:str
    registry_sha256:str
    installed_dependency_key:str


def reference(model_identity,manifest):
    entry,registry_sha=registry_entry(model_identity);path=ARTIFACTS/entry['name']
    if manifest['files'].get(str(REGISTRY))!=registry_sha or manifest['files'].get(str(path))!=entry['sha256']:
        raise ValueError('original_pinned_static_registry_and_artifact_required')
    return StaticNeckReference(model_identity,entry['sha256'],registry_sha,dependency_key(manifest))


def load(geometry,initial,ref):
    if type(ref)is not StaticNeckReference or ref.model_identity!=geometry.full_model.identity:
        raise ValueError('exact_owned_static_reference_required')
    entry,registry_sha=registry_entry(ref.model_identity)
    if registry_sha!=ref.registry_sha256 or entry['sha256']!=ref.artifact_sha256:raise ValueError('static_registry_changed')
    path=ARTIFACTS/entry['name']
    if path.is_symlink():raise ValueError('registered_static_artifact_required')
    with path.open('rb')as file:raw=file.read(LIMIT+1)
    if len(raw)>LIMIT or digest(raw)!=ref.artifact_sha256:raise ValueError('static_artifact_byte_binding')
    value=json.loads(raw)
    if set(value)!= {'schema','context','envelope','fresh_proof_elapsed_ns'}or value['schema']!='qualified-static-neck-artifact-v1':
        raise ValueError('static_artifact_schema')
    if value['context']!=context(geometry,initial,ref.installed_dependency_key):raise ValueError('static_proof_input_binding')
    envelope=value['envelope'];margin=envelope['margin_m']
    if (envelope['accepted']is not True or type(margin)not in(int,float)or not math.isfinite(margin)or margin<0
            or envelope['model']!=geometry.full_model.identity
            or envelope['proof']!='entire_cartesian_operating_box_plus_declared_static_scene_uncertainty'
            or not np.array_equal(envelope['centre'],geometry.policy.centre)
            or not np.array_equal(envelope['radius'],geometry.policy.radius)):
        raise ValueError('qualified_static_envelope_required')
    if geometry.static_envelope is not None:raise RuntimeError('static_neck_envelope_already_prepared')
    anchor=np.array(initial,copy=True);anchor.flags.writeable=False;geometry.static_envelope=(anchor,margin)
    return {**envelope,'preflight_policy':POLICY,'qualified_artifact_sha256':ref.artifact_sha256,
        'fresh_proof_elapsed_ns':value['fresh_proof_elapsed_ns'],'reused_qualified_static_proof':True}
