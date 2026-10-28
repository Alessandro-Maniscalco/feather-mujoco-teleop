"""Explicitly built numerical helper; no coherence, time or motion authority.

The Python complete-body guard still checks every observation and sample's
identity/time/coherence. All root norms retain its NumPy implementation. This
helper fuses fixed body/wheel arithmetic and comparisons without changing caps.
"""
import argparse,hashlib,importlib.util,json,platform,subprocess,sys,sysconfig
from pathlib import Path
import numpy as np

SOURCE=Path(__file__).with_name('_body_numeric_guard.c')
FLAGS=('-shared','-fPIC','-std=c11','-O2','-fno-fast-math','-ffp-contract=off')
_module=None
_module_key=None


def inputs():
    if sys.byteorder!='little'or platform.machine()!='x86_64':
        raise RuntimeError('explicit_native_body_guard_host_required')
    return dict(schema='body-numeric-guard-v1',source_sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
        loader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        python=sys.version,soabi=sysconfig.get_config_var('SOABI'),machine=platform.machine(),
        byteorder=sys.byteorder,flags=FLAGS)


def artifact_paths():
    record=inputs();key=hashlib.sha256(json.dumps(record,sort_keys=True).encode()).hexdigest()
    directory=SOURCE.parents[2]/'build'/'body-numeric-guard'
    return directory/('_body_numeric_guard-'+key+sysconfig.get_config_var('EXT_SUFFIX')),directory/(key+'.json'),key,record


def build():
    binary,receipt,key,record=artifact_paths()
    if binary.exists()or receipt.exists():raise FileExistsError('native_body_guard_artifact_already_exists')
    binary.parent.mkdir(parents=True,exist_ok=True)
    command=['/usr/bin/cc',*FLAGS,'-I'+sysconfig.get_path('include'),str(SOURCE),'-o',str(binary)]
    completed=subprocess.run(command,capture_output=True,text=True,timeout=60)
    if completed.returncode:raise RuntimeError('native_body_guard_compile:'+completed.stderr[-4000:])
    if inputs()!=record:raise RuntimeError('native_body_guard_build_inputs_changed')
    result=dict(inputs=record,key=key,binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        command=command,compiler=subprocess.run(['/usr/bin/cc','--version'],capture_output=True,text=True,check=True).stdout,
        compiler_stdout=completed.stdout,compiler_stderr=completed.stderr)
    with receipt.open('x')as stream:stream.write(json.dumps(result,indent=2)+'\n')
    return result


def load():
    global _module,_module_key
    binary,receipt,key,record=artifact_paths()
    if not binary.is_file()or not receipt.is_file():raise RuntimeError('native_body_guard_explicit_build_required')
    bound=json.loads(receipt.read_text())
    # JSON turns the explicit flag tuple into a list; compare canonical bytes.
    if (bound.get('key')!=key or json.dumps(bound.get('inputs'),sort_keys=True)!=json.dumps(record,sort_keys=True)or
            bound.get('binary_sha256')!=hashlib.sha256(binary.read_bytes()).hexdigest()):
        raise RuntimeError('native_body_guard_artifact_mismatch')
    if _module is not None:
        if _module_key!=key:raise RuntimeError('native_body_guard_source_changed_restart_required')
    else:
        spec=importlib.util.spec_from_file_location('_body_numeric_guard',binary)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        _module,_module_key=module,key
    return _module,dict(key=key,binary=str(binary),binary_sha256=bound['binary_sha256'],inputs=record)


FIELDS=(
    *(("body_"+name,20,False)for name in ('velocity','acceleration','jerk','effort','tracking')),
    *(("wheel_"+name,3,False)for name in ('velocity','acceleration','jerk','effort','tracking_velocity')),
    *(("root_"+group+"_"+name,3,True)for group in ('linear','angular')for name in ('velocity','acceleration','jerk')),
    ('body_velocity_difference_acceleration',20,False),('wheel_velocity_difference_acceleration',3,False),
    ('root_linear_velocity_difference_acceleration',3,True),('root_angular_velocity_difference_acceleration',3,True),
    ('body_velocity_second_difference_jerk',20,False),('wheel_velocity_second_difference_jerk',3,False),
    ('root_linear_velocity_second_difference_jerk',3,True),('root_angular_velocity_second_difference_jerk',3,True))
REASONS=tuple(name for name,_,_ in FIELDS[:5])+('body_joint_reserve',)+tuple(name for name,_,_ in FIELDS[5:])+('disabled_actuator_force',)
BITS={name:1<<i for i,name in enumerate(REASONS)}


class NumericGuard:
    def __init__(self,plant,limits):
        if plant.model.mj.nv!=29 or plant.model.mj.nu!=23 or plant.limits.physics_period_s!=.002:
            raise ValueError('exact_complete_body_native_guard_dimensions_required')
        self.module,self.diagnostics=load();self.body_profile=plant.limits;self.wheel_limits=limits.wheels
        p=plant.limits;w=limits.wheels;root=limits.root
        body=np.concatenate((p.array('velocity'),p.array('acceleration'),p.array('jerk'),p.array('effort'),
            p.tracking_error,p.lower,p.upper))
        wheel=np.array((w.velocity_rad_s,w.acceleration_rad_s2,w.jerk_rad_s3,w.effort_nm,w.tracking_velocity_rad_s))
        mapping=tuple(tuple(int(x)for x in indexes)for indexes in
            (plant.body_dofs,plant.wheel_dofs,plant.body_actuators,plant.wheel_actuators))
        self.caps=self.module.prepare(mapping,body,wheel)
        self._coherence_ids=tuple(tuple(int(x)for x in a)for a in(plant.body_qids,plant.model.qpos_ids,plant.model.dof_ids))
        if not np.array_equal(plant.wheel_qids,plant.wheel_dofs+1):raise ValueError('exact_free_root_wheel_mapping_required')
        self.root_caps={}
        for group,unit in (('linear','m'),('angular','rad')):
            for name,suffix in (('velocity','_s'),('acceleration','_s2'),('jerk','_s3')):
                self.root_caps['root_'+group+'_'+name]=getattr(root,group+'_'+name+'_'+unit+suffix)
            self.root_caps['root_'+group+'_velocity_difference_acceleration']=self.root_caps['root_'+group+'_acceleration']
            self.root_caps['root_'+group+'_velocity_second_difference_jerk']=self.root_caps['root_'+group+'_jerk']

    def coherent(self,o):
        raw=o.original
        arrays=(raw.qpos,raw.qvel,raw.qacc,raw.actuator_force,o.body.position,o.body.velocity,o.body.acceleration,
            o.wheels.position,o.wheels.velocity,o.wheels.acceleration,o.body_effort,o.wheel_effort,
            raw.arm_position,raw.arm_velocity,raw.arm_acceleration)
        if any(type(a)is not np.ndarray or a.dtype!=np.float64 for a in arrays):return None
        try:return bool(self.module.coherent(self.caps,arrays,*self._coherence_ids))
        except (ValueError,TypeError,BufferError,OverflowError):return None

    def finite_references(self,reference,wheels):
        arrays=tuple(getattr(s,k)for s in(reference,wheels)for k in('position','velocity','acceleration'))
        if any(type(a)is not np.ndarray or a.dtype!=np.float64 for a in arrays):return None
        try:return bool(self.module.finite_references(arrays))
        except (ValueError,TypeError,BufferError,OverflowError):return None

    def region_checks(self,profile,wheels):
        if profile.identity!=self.body_profile.identity or wheels.identity!=self.wheel_limits.identity:
            raise ValueError('exact_region_numeric_limits_required')
        return RegionNumericChecks(self.module,profile,wheels)

    def check(self,o,reference,wheels,previous_velocity,previous_acceleration,before_velocity):
        raw=o.original
        mask,packed=self.module.evaluate(self.caps,o.body.position,raw.qvel,raw.qacc,raw.actuator_force,
            reference.position,wheels.velocity,previous_velocity,previous_acceleration,before_velocity,o.support_enabled)
        data=np.frombuffer(packed,dtype='<f8');offset=0;values={}
        for name,size,norm in FIELDS if before_velocity is not None else FIELDS[:-4]:
            value=data[offset:offset+size];offset+=size
            if norm:
                value=np.abs(np.linalg.norm(value)).copy()
                if value>self.root_caps[name]+1e-8:mask|=BITS[name]
            values[name]=value
        if offset!=len(data):raise ValueError('exact_native_guard_result_layout_required')
        return tuple(name for name in REASONS if mask&BITS[name]),values

_EMPTY_INDICES=np.empty(0,dtype=np.intp)
_EMPTY_INDICES.flags.writeable=False

def _indices(mask,n=20):
    return np.fromiter((i for i in range(n)if mask&(1<<i)),dtype=np.intp)if mask else _EMPTY_INDICES

class RegionNumericChecks:
    """Pure comparisons; caller retains original rejection/authority order."""
    def __init__(self,module,profile,wheels):
        self.module=module
        caps=np.concatenate((profile.tracking_error,profile.motion_velocity,profile.array('acceleration'),
            profile.reference_jerk,profile.reference_velocity))
        wcaps=np.array((wheels.velocity_rad_s,wheels.acceleration_rad_s2,wheels.tracking_velocity_rad_s,wheels.reference_jerk_rad_s3))
        self.caps=module.region_prepare(caps,wcaps)
        body=np.concatenate((profile.lower,profile.upper,profile.tracking_error,profile.max_brake_time,profile.max_brake_travel,profile.motion_velocity))
        wheel=np.concatenate(tuple(np.broadcast_to(getattr(wheels,k),(3,))for k in("max_brake_time","max_brake_travel","motion_velocity")))
        self.reserve_caps=module.reserve_prepare(body,wheel)
    def evaluate(self,reference,measured,wheel_reference,measured_wheels,next_reference,next_wheels):
        states=(reference,measured,wheel_reference,measured_wheels,
            reference if next_reference is None else next_reference,
            wheel_reference if next_wheels is None else next_wheels)
        try:
            arrays=tuple(getattr(s,k)for s in states for k in('position','velocity','acceleration'))
            if any(type(a)is not np.ndarray for a in arrays):return None
            result=self.module.region_evaluate(self.caps,arrays)
        except (ValueError,TypeError,AttributeError,BufferError,OverflowError):
            # Malformed/extended inputs retain the original Python validator's
            # exact precedence and failure classification.
            return None
        measured_mask,wheel_bad,body_ok,wheel_ok,speed_mask,stationary_same=result
        indices=_indices
        return arrays,indices(measured_mask),bool(wheel_bad),bool(body_ok),bool(wheel_ok),indices(speed_mask),bool(stationary_same)


    def stopping_bad(self,stop,*,wheel=False):
        mask=self.module.reserve_evaluate(self.reserve_caps,tuple(getattr(stop,k)for k in('lower','upper','brake_time','brake_travel','peak_velocity')),wheel)
        return _indices(mask,3 if wheel else 20)

    def native_cell(self,centre,radius,low,high):
        score,mask=self.module.cell_evaluate(self.reserve_caps,centre,radius,low,high)
        return score,tuple(i for i in range(20)if mask&(1<<i))if mask else ()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--build',action='store_true');args=parser.parse_args()
    if not args.build:parser.error('explicit --build required')
    print(json.dumps(build(),indent=2))
