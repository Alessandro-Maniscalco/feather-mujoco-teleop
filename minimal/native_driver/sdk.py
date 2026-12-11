"""Pinned sole-use MuJoCo execution artifact; no input authority."""
import ctypes as ct,hashlib,json,os,shutil,subprocess,time,sys,stat
from pathlib import Path
import numpy as np,ruckig,mujoco
V=Path(__file__).resolve().parents[2];C=V/'neck-follow/candidate'
sys.path.insert(0,str(C/'src'))

from teleop_v2.distance_batch import mujoco_library
from teleop_v2.motion import JointState
from teleop_v2.wheel_motion import _direction
ROOT=Path(__file__).resolve().parent.parent
GROUPS=(range(7),range(7,14),range(14,16),range(16,17),range(17,20),range(20,23))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def build():
 src=Path(__file__).with_name('driver.c');mp=Path(mujoco.__file__).parent;lib=mujoco_library();out=ROOT/'build/native-driver/driver.so'
 out.parent.mkdir(parents=True,exist_ok=True)
 compiler=shutil.which(os.environ.get('CC','cc'))
 if compiler is None:raise RuntimeError('C compiler not found; install cc or set CC to an executable')
 cmd=[compiler,'-shared','-fPIC','-std=c11','-O2','-fno-fast-math','-ffp-contract=off','-I'+str(mp/'include'),str(src),str(lib),'-Wl,-rpath,'+str(mp),'-lm','-o',str(out)]
 r=subprocess.run(cmd,capture_output=True,text=True,timeout=60)
 record=dict(command=cmd,returncode=r.returncode,stderr=r.stderr,source_sha256=sha(src),mujoco_version=mujoco.__version__,mujoco_binary_sha256=sha(lib),ruckig_version=ruckig.__version__,ruckig_binary_sha256=sha(ruckig.__file__))
 if r.returncode:raise RuntimeError(record)
 record['binary_sha256']=sha(out);(ROOT/'build/native-driver/BUILD_V1.json').write_text(json.dumps(record,indent=2)+'\n');return record
_prepared = None

def _file_identity(path):
 s=Path(path).stat()
 if not stat.S_ISREG(s.st_mode):raise ValueError('native_artifact_regular_file')
 return (s.st_dev,s.st_ino,s.st_mode,s.st_size,s.st_mtime_ns,s.st_ctime_ns)

def prepare():
 """Verify/load before control; reject any later artifact identity drift."""
 global _prepared
 if _prepared is not None:
  library,identities,versions=_prepared
  if versions!=(ruckig.__version__,mujoco.__version__):raise ValueError('native_dependency_version_drift')
  try:unchanged=all(_file_identity(p)==identity for p,identity in identities)
  except OSError:unchanged=False
  if not unchanged:raise ValueError('native_artifact_identity_drift')
  return library
 paths=(ROOT/'build/native-driver/BUILD_V1.json',ROOT/'native_driver/driver.c',ROOT/'build/native-driver/driver.so',Path(ruckig.__file__),mujoco_library())
 identities=tuple((p,_file_identity(p))for p in paths)
 receipt=json.loads(paths[0].read_text())
 expected=(receipt['source_sha256'],receipt['binary_sha256'],receipt['ruckig_binary_sha256'],receipt['mujoco_binary_sha256'])
 if tuple(sha(p)for p in paths[1:])!=expected:raise ValueError('native_artifact_sha256')
 if (receipt['ruckig_version'],receipt['mujoco_version'])!=(ruckig.__version__,mujoco.__version__):raise ValueError('native_dependency_version')
 library=ct.CDLL(str(paths[2]))
 if any(_file_identity(p)!=identity for p,identity in identities):raise ValueError('native_artifact_identity_drift')
 _prepared=(library,identities,(ruckig.__version__,mujoco.__version__))
 return library

class Driver:
 def __init__(self,plant,collision=True,initial_positions=None,*,input_lifetime_ns=200_000_000):
  if type(input_lifetime_ns)is not int or input_lifetime_ns not in (200_000_000,400_000_000,500_000_000):raise ValueError("explicit_native_input_lifetime_required")
  if collision:
   from collision import ModeledCollision
  self.p=plant;plant.observed_stages.validate();self.authority_generations=np.zeros(6,dtype=np.int64);self.collision=ModeledCollision(plant.model,plant.body_qids)if collision else None;self.collisions=[];self.history=[];self.sequence=0;self.program=None;self.wheel_basis=None;self.wheel_anchor=None
  self.lib=prepare();L=self.lib
  L.driver_create.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_void_p,ct.c_void_p,ct.c_int64];L.driver_create.restype=ct.c_void_p
  L.driver_fault.argtypes=[ct.c_void_p];L.driver_destroy.argtypes=[ct.c_void_p];L.driver_generation.argtypes=[ct.c_void_p,ct.c_int];L.driver_generation.restype=ct.c_uint64
  L.driver_rejected_reference.argtypes=[ct.c_void_p,ct.POINTER(ct.c_double),ct.POINTER(ct.c_int)]
  L.driver_rejected_reference.restype=ct.c_int
  L.driver_rearm.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int64,ct.c_int];L.driver_rearm.restype=ct.c_int
  L.driver_rollback_rearm.argtypes=[ct.c_void_p,ct.c_void_p];L.driver_rollback_rearm.restype=ct.c_int
  L.driver_commit_rearm.argtypes=[ct.c_void_p]
  L.driver_signal.argtypes=[ct.c_void_p,ct.c_uint,ct.c_int];L.driver_install.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_void_p,ct.c_uint];L.driver_run.argtypes=[ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_uint,ct.c_int,ct.c_int]
  p=plant;ids=np.array([*p.body_qids,*p.wheel_qids,*p.body_dofs,*p.wheel_dofs,*p.body_actuators,*p.wheel_actuators],dtype=np.int32)
  caps=np.empty((23,9));caps[:20]=np.array([p.limits.lower,p.limits.upper,p.limits.reference_velocity,p.limits.reference_acceleration,p.limits.reference_jerk,p.limits.motion_velocity,p.limits.array('effort'),p._kp,p._kv]).T
  w=p.drive_limits;caps[20:]=np.array([[-1e100,1e100,w.reference_velocity_rad_s,w.reference_acceleration_rad_s2,w.reference_jerk_rad_s3,w.velocity_rad_s,w.effort_nm,p._drive_gain[j],0]for j in range(3)])
  self.caps=caps;self.ctx=L.driver_create(p.model.mj._address,p.data._address,ids.ctypes.data,caps.ctypes.data,input_lifetime_ns)
  if not self.ctx:raise RuntimeError('unsupported_model')
  try:
   if len(p.gripper_actuators):
    L.driver_configure_grippers.argtypes=[ct.c_void_p,ct.c_void_p]
    L.driver_configure_grippers.restype=ct.c_int
    L.driver_gripper_target.argtypes=[ct.c_void_p,ct.c_int,ct.c_double,ct.c_int64]
    L.driver_gripper_target.restype=None
    if not L.driver_configure_grippers(self.ctx,p.gripper_actuators.ctypes.data):
     raise RuntimeError('unsupported_gripper_model')
   self.execution_artifacts=(Path(__file__).resolve(),ROOT/'native_driver/driver.c',ROOT/'build/native-driver/BUILD_V1.json',ROOT/'build/native-driver/driver.so')
   self.state=np.zeros((3,23));self.state[0]=np.r_[p._interval_reference.position,p._interval_wheels.position] if initial_positions is None else initial_positions;self.stride=73+p.model.mj.nq+3*p.model.mj.nv+p.model.mj.nu+36
   L.driver_geometry.argtypes=[ct.c_void_p,ct.c_void_p];L.driver_sync.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int64];L.driver_health.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int64]
   geometry=np.array([*(site for side,site in p.site_ids),p.base_body_id],dtype=np.int32);L.driver_geometry(self.ctx,geometry.ctypes.data);L.driver_sync(self.ctx,self.state.ctypes.data,p.revision)
  except BaseException as error:
   try:self.close()
   except BaseException as cleanup:
    raise BaseExceptionGroup('native_driver_initialization_and_cleanup_failed',[error,cleanup]) from error
   raise

 def rearm_at_rest(self,allow_stop_clear):
  # The owner has already checked measured rest and original authority.
  # Keep the state buffer allocated at startup and preserve the native context.
  if type(allow_stop_clear)is not bool:raise ValueError('explicit_stop_clear_required')
  return bool(self.lib.driver_rearm(self.ctx,self.state.ctypes.data,self.p.revision,int(allow_stop_clear)))

 def rollback_rearm(self):return bool(self.lib.driver_rollback_rearm(self.ctx,self.state.ctypes.data))
 def commit_rearm(self):self.lib.driver_commit_rearm(self.ctx)

 def set_collision_coverage(self,original_deadline_ns):
  self.lib.driver_coverage.argtypes=[ct.c_void_p,ct.c_int64];self.lib.driver_coverage(self.ctx,original_deadline_ns)
 def configure_directional_collision(self,first,second):
  pairs=np.ascontiguousarray(np.column_stack((first,second)),dtype=np.int32)
  self.lib.driver_configure_directional_collision.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int]
  self.lib.driver_configure_directional_collision.restype=ct.c_int
  if not self.lib.driver_configure_directional_collision(self.ctx,pairs.ctypes.data,len(pairs)):
   raise RuntimeError('unsupported_directional_collision_model')
 def directional_blocks(self):
  self.lib.driver_directional_blocks.argtypes=[ct.c_void_p]
  self.lib.driver_directional_blocks.restype=ct.c_uint64
  return self.lib.driver_directional_blocks(self.ctx)
 def configure_practice_stand(self,stand,robot):
  self.lib.driver_configure_practice_stand.argtypes=[ct.c_void_p,ct.c_int,ct.c_int]
  self.lib.driver_configure_practice_stand.restype=ct.c_int
  if not self.lib.driver_configure_practice_stand(self.ctx,stand,robot):
   raise RuntimeError('invalid_practice_stand_model')
 def stand_impact_limits(self):
  self.lib.driver_stand_impact_limits.argtypes=[ct.c_void_p]
  self.lib.driver_stand_impact_limits.restype=ct.c_uint64
  return self.lib.driver_stand_impact_limits(self.ctx)
 def recover_collision(self,original_y_deadline_ns):
  self.lib.driver_recover_collision.argtypes=[ct.c_void_p,ct.c_int64]
  return bool(self.lib.driver_recover_collision(self.ctx,original_y_deadline_ns))
 def close(self):
  if self.ctx:self.lib.driver_destroy(self.ctx);self.ctx=None
 def signal(self,mask=63,stop=False):self.lib.driver_signal(self.ctx,mask,int(stop))
 def set_gripper_target(self,side,target,deadline):
  self.lib.driver_gripper_target(self.ctx,side,target,deadline)
 def rejected_reference(self):
  point=(ct.c_double*3)();mode=ct.c_int()
  axis=self.lib.driver_rejected_reference(self.ctx,point,ct.byref(mode))
  if axis<0:return None
  return dict(axis=axis,mode=mode.value,position=point[0],velocity=point[1],acceleration=point[2],
              lower=self.caps[axis,0],upper=self.caps[axis,1],velocity_limit=self.caps[axis,2])
 def run(self,*,steps=20,inject_step=-1,inject_mask=0,inject_stop=False,delay_us=0,checkpoint=None,checkpoint_steps=None):
  if self.collision is not None:
   checked=self.p.observe();verdict=self.collision.check(checked.qpos);self.collisions.append(dict(revision=checked.revision,sample_ns=checked.sample_ns,accepted=verdict.accepted,reason=verdict.reason))
   if not verdict.accepted:self.signal(stop=True)
  if checkpoint is not None and not callable(checkpoint):raise ValueError('bounded_native_checkpoint_steps')
  if checkpoint is not None and checkpoint_steps is None:
   checkpoint_steps=(steps//2,) if steps>=2 else ()
  if checkpoint is not None and (type(checkpoint_steps)is not tuple or
      any(type(x)is not int for x in checkpoint_steps) or
      tuple(sorted(set(checkpoint_steps)))!=checkpoint_steps or
      any(not 0<x<steps for x in checkpoint_steps)):
   raise ValueError('bounded_native_checkpoint_steps')
  wall=time.monotonic_ns();cpu=time.thread_time_ns();parts=[]
  def run_part(count,offset):
   out=np.zeros((count,self.stride));stamps=np.zeros((count,166),np.int64)
   injection=inject_step-offset if offset<=inject_step<offset+count else -1
   n=self.lib.driver_run(self.ctx,count,out.ctypes.data,stamps.ctypes.data,injection,inject_mask,int(inject_stop),delay_us)
   if n<0:raise ValueError('native_run_rejected:'+str(n))
   out=out[:n];stamps=stamps[:n]
   if n:self.state=out[-1,4:73].reshape(3,23).copy()
   self.p.revision+=n;self.p._interval_reference=JointState(*self.state[:,:20].copy());self.p._interval_wheels=JointState(*self.state[:,20:].copy())
   self.p.observed_stages.capture_after_full_forward(self.p.data)
   parts.append((out,stamps))
   return n,out,stamps
  if checkpoint is not None and steps>=2:
   offset=0
   for boundary in (*checkpoint_steps,steps):
    count=boundary-offset;n,out,stamps=run_part(count,offset)
    if n!=count:break
    offset=boundary
    if boundary<steps:
     qpos=out[-1,73:73+self.p.model.mj.nq].copy()
     checkpoint(dict(step_count=offset,revision=int(out[-1,2]),sample_ns=int(stamps[-1,1]),
       simulation_s=float(out[-1,1]),qpos=qpos))
  else:run_part(steps,0)
  out=np.concatenate([part[0] for part in parts]);stamps=np.concatenate([part[1] for part in parts])
  n=len(out);cpu=time.thread_time_ns()-cpu;wall=time.monotonic_ns()-wall
  row=dict(wall_ns=wall,cpu_ns=cpu,steps=n,simulation_s=n*.002,fault=self.lib.driver_fault(self.ctx),stamps=stamps,raw=out);return row
