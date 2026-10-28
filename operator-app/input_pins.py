"""Pre-launch qualification inputs, checked again after the owned route exits.

Only explicit code/runtime roots are inspected. No environment dump, credentials,
robot SDK, camera owner or hardware control is involved.
"""
from pathlib import Path
import hashlib,json,shutil,sys,sysconfig,time,importlib.metadata,platform,threading

ROOT=Path(__file__).resolve().parents[1]
NODE=Path('/home/alessandro/.local/opt/node-v24.19.0-linux-x64/bin/node')
CHROME=Path('/home/alessandro/.cache/ms-playwright/chromium-1243/chrome-linux64/chrome')
INITIAL=ROOT/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json'
ADMISSION_POLICY='full_byte_scan_before_admission_v1'

def digest(path):
 h=hashlib.sha256()
 with Path(path).open('rb')as f:
  for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
 return h.hexdigest()

def verify(manifest):
 errors=[]
 for name,expected in manifest['files'].items():
  try:actual=digest(name)
  except OSError:actual=None
  if actual!=expected:errors.append(name)
 return errors

class AdmissionVerification:
 """Full original-byte scan overlapped with disarmed initialization only."""
 def __init__(self,manifest):
  self.files=dict(manifest['files']);self.errors=None;self.exception=None
  self.receipt=dict(policy=ADMISSION_POLICY,files=len(self.files),started_ns=time.monotonic_ns(),finished_ns=None,joined=False)
  self.thread=threading.Thread(target=self._run,name='teleop-startup-integrity',daemon=True);self.thread.start()
 def _run(self):
  try:self.errors=verify(dict(files=self.files))
  except BaseException as error:self.exception=type(error).__name__+':'+str(error)
  finally:self.receipt['finished_ns']=time.monotonic_ns()
 def finish(self,timeout_s=5):
  self.thread.join(timeout_s);self.receipt['joined']=not self.thread.is_alive()
  if not self.receipt['joined']:raise TimeoutError('original_integrity_scan_not_complete')
  if self.exception is not None:raise RuntimeError('original_integrity_scan_failed:'+self.exception)
  if self.errors:raise RuntimeError('original_input_bytes_changed:'+','.join(self.errors[:4]))
  self.receipt['complete']=True;return dict(self.receipt)
 def close(self):
  self.thread.join(.05);self.receipt['joined']=not self.thread.is_alive()
  self.receipt.update(errors=self.errors,exception=self.exception)
  return dict(self.receipt)

def verification_before_launch(manifest):
 """Preparation already hashed all inputs; the child closes the second scan
 before publishing readiness/admitting motion. Terminal verification stays full.
 """
 policy=manifest.get('startup_integrity_policy')
 if policy is None:return verify(manifest)
 if policy!=ADMISSION_POLICY:raise ValueError('declared_admission_integrity_policy_required')
 return []

def prepare(snapshot,profile,dataset,browser,invocation_started_ns,*,body_configuration=None):
 began=time.monotonic_ns();files={};copies={}
 def add(path):
  p=Path(path).absolute()
  if not p.is_file():raise FileNotFoundError(p)
  files[str(p)]=digest(p)
 # Every executable entry/helper in this small application, not trial outputs.
 for p in (ROOT/'operator-app').iterdir():
  if p.is_file()and p.suffix in('.py','.mjs'):add(p)
 external=snapshot/'external';external.mkdir()
 selected={'initial-state':INITIAL,'profile':profile,'browser-probe':browser}
 if body_configuration is not None:
  from body_entry import load_configuration,required_inputs
  configuration=load_configuration(body_configuration,profile)
  from teleop_v2.evidence import source_manifest
  candidate=ROOT/'neck-follow/candidate'
  declared=source_manifest(candidate)
  for relative in dict(declared['files'],**declared['runtime_artifacts']):add(candidate/relative)
  for i,source in enumerate(required_inputs(body_configuration,configuration)):
   selected['body-input-'+str(i)]=source
 if body_configuration is None and json.loads(Path(profile).read_text()).get('neck_preflight_policy')is not None:
  candidate_src=str(ROOT/'neck-follow/candidate/src')
  if candidate_src not in sys.path:sys.path.insert(0,candidate_src)
  from teleop_v2.neck_catalog import REGISTRY,selected_artifact
  _,artifact,expected,_=selected_artifact(json.loads(Path(profile).read_text()))
  if digest(artifact)!=expected:raise ValueError('registered_static_artifact_changed')
  selected.update(neck_static_registry=REGISTRY,neck_static_artifact=artifact)
 if dataset is not None:selected['controller-course']=dataset
 vendor=ROOT/'operator/preview/node_modules'
 for name in('three.module.js','three.core.js'):selected['vendor-'+name]=vendor/'three/build'/name
 for label,p in selected.items():
  add(p);target=external/(label+Path(p).suffix);shutil.copy2(p,target)
  if digest(target)!=files[str(Path(p).absolute())]:raise RuntimeError('archive_input_changed')
  copies[str(Path(p).absolute())]=str(target.relative_to(snapshot))
 model_manifest=ROOT/'neck-follow/candidate/profiles/model-manifest.json';add(model_manifest)
 for name,expected in json.loads(model_manifest.read_text())['files'].items():
  add(name)
  if files[str(Path(name).absolute())]!=expected:raise RuntimeError('model_asset_pin_mismatch')
 for p in [Path(sys.executable),Path(sys.executable).resolve(),NODE,CHROME,
           ROOT/'operator/preview/package-lock.json',ROOT/'operator/preview/package.json']:
  add(p)
 for p in CHROME.parent.rglob('*'):
  if p.is_file()and(p.suffix in('.so','.pak','.bin','.dat')or p.name=='chrome_crashpad_handler'):add(p)
 # Pin installed Python package code and native libraries, including cmeel's
 # transitive libraries, without initializing any of their device interfaces.
 package_roots=sorted({Path(sysconfig.get_paths()['purelib']).resolve(),
                       *(Path(p).resolve()for p in sys.path if Path(p).name=='site-packages')})
 package_roots=[p for p in package_roots if not any(p!=q and p.is_relative_to(q)for q in package_roots)]
 for package_root in package_roots:
  for p in package_root.rglob('*'):
   if p.is_file()and '__pycache__'not in p.parts and (p.suffix in('.py','.so','.pth')or '.so.'in p.name or p.name in('METADATA','RECORD')):add(p)
 for name in('three','playwright','playwright-core'):
  for p in (vendor/name).rglob('*'):
   if p.is_file()and p.suffix in('.js','.mjs','.json'):add(p)
 sqlite_identity=None
 if json.loads(Path(profile).read_text()).get('owner_smt_policy')is not None:add('/usr/include/linux/prctl.h')
 if json.loads(Path(profile).read_text()).get('planner_archive_policy')is not None:
  import sqlite3,_sqlite3
  for p in Path(sqlite3.__file__).parent.glob('*.py'):add(p)
  add(_sqlite3.__file__)
  libraries={Path(line.split()[-1]).resolve()for line in Path('/proc/self/maps').read_text().splitlines()
   if '/libsqlite3.so'in line and line.split()[-1].startswith('/')}
  if len(libraries)!=1:raise RuntimeError('exact_sqlite_native_library_required')
  for p in libraries:add(p)
  sqlite_identity=dict(version=sqlite3.sqlite_version,native_extension=str(Path(_sqlite3.__file__).resolve()),libraries=sorted(map(str,libraries)))
 manifest=dict(schema=1,invocation_started_ns=invocation_started_ns,pinning_started_ns=began,pinning_finished_ns=time.monotonic_ns(),
  files=files,archived_external=copies,python=platform.python_version(),kernel=platform.release(),sqlite=sqlite_identity,
  startup_integrity_policy=json.loads(Path(profile).read_text()).get('startup_integrity_policy'),
  package_roots=[str(p)for p in package_roots],packages={d.metadata['Name']:d.version for d in importlib.metadata.distributions()},
  environment={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1','PYTHONDONTWRITEBYTECODE':'1'},
  body_configuration=None if body_configuration is None else str(Path(body_configuration).resolve()),
  scope='Exact selected inputs and installed package code/native files. System OS/driver identity is recorded; this is not a portable container or physical-device calibration.')
 (snapshot.parent/'input-pins.json').write_text(json.dumps(manifest,indent=2)+'\n')
 return manifest
