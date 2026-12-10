"""Read installed SDK metadata/source, never import it or initialize hardware."""
import argparse,ast,hashlib,importlib.metadata,json,platform
from pathlib import Path

KEY_CLASSES={'Robstride7MArm','Robstride7MArmConfig','ArmsSystem','Telemetry','RobstrideMotor','RobstrideMotorTelemetry',
             'ZedCameraService','ZedCameraServiceConfig','TelemetryManager','TimedCircularBuffer','FeatherTelemetry',
             'FeatherRobot','FeatherRobotConfig'}
KEY_METHODS={'set_targets','set_op_targets','set_control_mode','capture_position','freeze','disable','home','clean_parameters',
             '_disable','_on_abort','_abort_impl','get_state','get_last_data','get_latest_timestamp','get_timestamp_at',
             'capture_image','reset_camera','detect_broken_pipeline','append','get_latest','get_latest_value',
             'getitem_default','update_telemetry','_update_param','__init__','_initialize','recalibrate',
             '_init_comms_manager','_create_services_and_actuator_systems','_init_actuators_and_actuator_systems',
             '_set_exit_handlers'}
KEY_FUNCTIONS={'currtime','currtime_ns'}
KEY_LIFECYCLE_FUNCTIONS={'initialize_feather_system'}

def safe_default(node,argument=''):
    # Signatures can contain literals/secrets. Only export numeric/mode values.
    if any(x in argument.lower() for x in ('secret','token','password','credential','passcode','api_key')):
        return '<default omitted>'
    if isinstance(node,ast.Constant):
        value=node.value
        if value is None or isinstance(value,(bool,int,float)):return value
        if value in ('targets','impedance','operation','position','freeze','disable'):return value
        return '<literal omitted>'
    return '<expression>'

def called_name(node):
    if isinstance(node,ast.Name):return node.id
    if isinstance(node,ast.Attribute):
        root=called_name(node.value)
        return root+'.'+node.attr if root else node.attr
    return ''

def inspect_function(item):
    positional=item.args.posonlyargs+item.args.args
    defaults={arg.arg:safe_default(value,arg.arg) for arg,value in zip(positional[-len(item.args.defaults):],item.args.defaults)} if item.args.defaults else {}
    defaults.update({arg.arg:safe_default(value,arg.arg) for arg,value in zip(item.args.kwonlyargs,item.args.kw_defaults) if value is not None})
    calls=sorted({name for call in ast.walk(item) if isinstance(call,ast.Call) and (name:=called_name(call.func))})
    return dict(method=item.name,arguments=[x.arg for x in positional+item.args.kwonlyargs],defaults=defaults,direct_calls=calls)

def inspect_source(path):
    raw=Path(path).read_bytes();tree=ast.parse(raw);found=[]
    for cls in ast.walk(tree):
        if isinstance(cls,ast.ClassDef) and cls.name in KEY_CLASSES:
            for item in cls.body:
                if isinstance(item,(ast.FunctionDef,ast.AsyncFunctionDef)) and item.name in KEY_METHODS:
                    found.append(dict(class_name=cls.name,**inspect_function(item)))
    return dict(file=Path(path).name,sha256=hashlib.sha256(raw).hexdigest(),methods=found,
                clock_functions=[inspect_function(item) for item in tree.body if isinstance(item,ast.FunctionDef) and item.name in KEY_FUNCTIONS],
                lifecycle_functions=[inspect_function(item) for item in tree.body if isinstance(item,ast.FunctionDef) and item.name in KEY_LIFECYCLE_FUNCTIONS],
                mentions_gravity_compensation=b'apply_gravity_compensation' in raw,
                mentions_cannot_enter_safe_stop=b'CANNOT_ENTER_SAFE_STOP' in raw,
                scope='Static signatures/direct call names only, not runtime/indirect-call qualification')


def probe(config=None):
    out=dict(scope='Read-only filesystem/metadata, no SDK import or hardware discovery',platform=platform.system(),architecture=platform.machine(),hardware_initialized=False)
    try:dist=importlib.metadata.distribution('feathersdk')
    except importlib.metadata.PackageNotFoundError:
        out.update(sdk_installed=False,blockers=['Feather SDK is not installed in this interpreter'])
    else:
        out.update(sdk_installed=True,sdk_version=dist.version,source=[])
        for file in dist.files or []:
            text=str(file)
            if text.endswith(('/actuator_systems/arms_system.py','/actuators/telemetry.py','/robstride/robstride_motor.py',
                              '/utils/time.py','/services/camera_service.py','/telemetry/telemetry.py','/telemetry/circular_buffer.py',
                              '/robot/robot.py')):
                out['source'].append(inspect_source(dist.locate_file(file)))
        out['blockers']=[]
        if dist.version!='0.2.0':out['blockers'].append('Installed SDK differs from documented 0.2.0; exact adapter review required')
        if not out['source']:out['blockers'].append('Required Python source unavailable; capability qualification required')
    try:out['zed_python_distribution_version']=importlib.metadata.version('pyzed')
    except importlib.metadata.PackageNotFoundError:
        out['zed_python_distribution_version']=None  # system SDK may exist without Python package metadata
    if config is not None:
        path=Path(config)
        out['config_sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
        # Contents/paths are deliberately omitted: configuration may have secrets.
    out['required_site_checks']=['Motor timestamp units/epoch and oldest per-field age','Observed target mode for both arms',
        'Coherent value/time acquisition and qualified field/joint skew',
        'SDK-calibrated versus raw values; no duplicate sign/homing-offset conversion',
        'Approved joint mapping/payload/gravity/limits','One qualified trajectory owner with preview/expiry',
        'Actual SDK freeze/watchdog behavior and configured safe-stop policy','Physical Stop and torso support',
        'Constructor/initialization/exit-handler side effects and the existing robot process owner',
        'Actual camera model/lens/calibration and rectified eye/raster',
        'Atomic image/timestamp source, exposure reference and clock epoch',
        'Measured optical pose bracket at exposure, not current/desired head pose']
    out['execution_authorized']=False
    return out

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--config',type=Path);parser.add_argument('--output',type=Path);args=parser.parse_args()
    result=probe(args.config);text=json.dumps(result,indent=2)+'\n'
    if args.output:args.output.write_text(text)
    else:print(text,end='')
