"""Explicit cold-built/pinned native exact stop kernel; never grants motion."""
import ctypes,hashlib,json,subprocess,math,os
from pathlib import Path
import numpy as np
from .stopping_reserve import StoppingSet
SHA=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
FLAGS=('-O3','-fPIC','-shared','-std=c11','-fno-fast-math','-ffp-contract=off','-fno-ident','-Wl,--build-id=none')
class NativeStoppingKernel:
 def __init__(self,path,expected_sha256,*,expected_source_sha256):
  source=Path(__file__).with_name('stopping_reserve_kernel.c')
  if SHA(source)!=expected_source_sha256 or SHA(path)!=expected_sha256:raise ValueError('exact_stopping_kernel_source_and_binary')
  self.identity=hashlib.sha256((expected_source_sha256+':'+expected_sha256).encode()).hexdigest();self.source_sha256=expected_source_sha256;self.binary_sha256=expected_sha256;self.path=str(Path(path).resolve());self._profiles={};self._lib=ctypes.CDLL(self.path)
  self.function=self._lib.teleop_stopping_set_v1;self.function.argtypes=[ctypes.c_size_t,*([ctypes.c_void_p]*8),ctypes.c_double,ctypes.c_void_p];self.function.restype=ctypes.c_int
 @classmethod
 def build(cls,directory,compiler='cc'):
  directory=Path(directory);directory.mkdir(parents=True,exist_ok=True);source=Path(__file__).with_name('stopping_reserve_kernel.c');h=SHA(source);out=directory/('stopping-'+h[:20]+'.so');temporary=out.with_suffix('.tmp.so')
  r=subprocess.run([compiler,*FLAGS,str(source),'-o',str(temporary),'-lm'],capture_output=True,text=True,timeout=20)
  if r.returncode:raise RuntimeError('stopping_kernel_build_failed:'+r.stderr)
  os.replace(temporary,out);kernel=cls(out,SHA(out),expected_source_sha256=h)
  receipt=dict(schema='native-stopping-kernel-build-v1',source=str(source),source_sha256=h,binary=str(out.resolve()),binary_sha256=SHA(out),identity=kernel.identity,flags=FLAGS,compiler=compiler)
  (directory/'BUILD.json').write_text(json.dumps(receipt,indent=2)+'\n');return kernel
 def bind(self,profile):
  key=id(profile)
  if key not in self._profiles:
   n=len(profile.names);arrays=tuple(np.ascontiguousarray(np.broadcast_to(getattr(profile,name),(n,)),dtype=float)for name in('reference_velocity','reference_acceleration','reference_jerk','motion_velocity'))
   if not 1<=n<=20 or any(not np.isfinite(x).all()for x in arrays):raise ValueError('finite_kernel_profile')
   self._profiles[key]=(profile,n,arrays,tuple(int(x.ctypes.data)for x in arrays))
  return self._profiles[key]
 def stopping_set(self,position,velocity,acceleration,profile,*,reaction_s=0.,ordinary_mask=None):
  _,n,limits,pointers=self.bind(profile)
  if type(reaction_s)not in(int,float)or not math.isfinite(reaction_s)or not 0<=reaction_s<=.065:raise ValueError('declared_reaction_at_most65ms')
  values=tuple(np.ascontiguousarray(x,dtype=float)for x in(position,velocity,acceleration))
  if any(x.shape!=(n,)for x in values):raise ValueError('finite_typed_state_shape')
  mask=np.ones(n,dtype=np.uint8)if ordinary_mask is None else np.asarray(ordinary_mask)
  if mask.shape!=(n,)or(mask.dtype!=np.dtype(bool)and ordinary_mask is not None):raise ValueError('explicit_axis_phase_mask')
  mask=np.ascontiguousarray(mask,dtype=np.uint8);out=np.empty(12*n)
  rc=self.function(n,*(int(x.ctypes.data)for x in values),*pointers,int(mask.ctypes.data),float(reaction_s),int(out.ctypes.data))
  if rc:raise ValueError('native_stopping_set_rejected:'+str(rc))
  rows=out.reshape(12,n);return StoppingSet(*rows[:6],tuple(rows[6:]))
