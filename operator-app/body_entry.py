"""Explicit qualification entry for the unadmitted complete-body MuJoCo owner.

The old operator selection stays unchanged. This loader grants no motion;
startup/Enable and all operator/session/feedback/video gates remain in the owner.
"""
from dataclasses import fields
import hashlib,json,re,subprocess
from pathlib import Path
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.model import PROJECT


def validate_launch_mode(configuration_path,test_seconds,attended_preview,lifetime):
    """Persistent unqualified preview needs an explicit, exact owned parent.

    Service lifetime grants no input/motion authority. Finite qualification
    remains the default; a preview is never automatically restarted or enabled.
    """
    if type(attended_preview)is not bool:
        raise ValueError('explicit_attended_body_preview_flag_required')
    if test_seconds is not None and(type(test_seconds)is not int or not 10<=test_seconds<=145):
        raise ValueError('finite_app_test_10_to_145_seconds')
    if not attended_preview:
        if configuration_path is not None and test_seconds is None:
            raise ValueError('body_entry_is_finite_qualification_only')
        return 'finite_qualification'if test_seconds is not None else'operator_parent'
    if configuration_path is None or test_seconds is not None or lifetime is None:
        raise ValueError('explicit_parent_bound_body_preview_required')
    from teleop_v2.lifetime import unit_name
    receipt=json.loads((lifetime.output/'service-command.json').read_text())
    parent=receipt.get('parent_unit')
    if (receipt.get('scope_id')!=lifetime.token or receipt.get('unit')!=unit_name(lifetime.token)or
            receipt.get('lifetime_policy')!='operator_parent_bound_v1'or
            type(parent)is not str or re.fullmatch(r'teleop-v2-operator-parent-[0-9a-f]{32}\.service',parent)is None):
        raise ValueError('exact_attended_preview_parent_receipt_required')
    actual=subprocess.run(['systemctl','--user','show',receipt['unit'],
        '--property=BindsTo','--property=PartOf','--property=RuntimeMaxUSec'],
        capture_output=True,text=True,timeout=3,check=True)
    properties=dict(line.split('=',1)for line in actual.stdout.splitlines()if'='in line)
    if (parent not in properties.get('BindsTo','').split()or
            parent not in properties.get('PartOf','').split()or
            properties.get('RuntimeMaxUSec')!='infinity'):
        raise ValueError('actual_attended_preview_parent_binding_required')
    return 'unqualified_attended_body_preview'


def load_configuration(path,arm_profile):
    raw=json.loads(Path(path).read_text())
    launch_guard=raw.pop("motion_guard",None)
    if launch_guard is not None and raw.get("motion_policy")!="guarded_targets_v1":raise ValueError("unexpected_motion_guard_launch_selection")
    expected={f.name for f in fields(BodyConfiguration)}
    defaults=dict(arm_control_policy='resolved_rate_v1',park_activation_cycles=1,
        root_pose_error_policy='independent_pair_v1',disabled_hold_policy='fixed_initial_hold_v1',
        scheduling_policy='serialized_fair_v1',enable_proof_policy='stationary_8ms_10ms_v1',
        actuation_timing_policy='current_reference_interval_v1',motion_policy='certified_segments_v1')
    # Optional legacy fields evolve independently. A partially upgraded file
    # may omit any defaulted field; required omissions and unknown fields still
    # refuse. An explicitly selected newer policy is never silently replaced.
    required=expected-set(defaults)
    if (type(raw)is not dict or not required<=set(raw)or not set(raw)<=expected):
        raise ValueError('strict_complete_body_configuration_required')
    raw={**defaults,**raw}
    if(type(raw['files'])is not list or any(type(x)is not list or len(x)!=2 for x in raw['files'])or
            type(raw['initial_qpos'])is not list or type(raw['park_position'])is not list or
            type(raw['root_errors'])is not list or type(raw['controls'])is not dict):
        raise ValueError('explicit_complete_body_configuration_fields_required')
    configuration=BodyConfiguration(tuple(tuple(x)for x in raw['files']),
        tuple(raw['initial_qpos']),tuple(raw['park_position']),BodyInputPolicy(**raw['controls']),
        tuple(raw['root_errors']),raw['guard_backend'],raw['arm_control_policy'],raw['park_activation_cycles'],raw['root_pose_error_policy'],raw['disabled_hold_policy'],raw['scheduling_policy'],raw['enable_proof_policy'],raw['actuation_timing_policy'],raw['motion_policy'])
    configuration.load()
    if configuration.files[0]!=(str(Path(arm_profile).resolve()),hashlib.sha256(Path(arm_profile).read_bytes()).hexdigest()):
        raise ValueError('body_entry_arm_profile_must_match_exactly')
    return configuration


def required_inputs(path,configuration):
    from teleop_v2.distance_batch import library_path
    result=[Path(path).resolve(),*(Path(name)for name,_ in configuration.files),library_path()]
    guard=motion_guard_binding(path,configuration)
    if guard is not None:
        result.append(Path(guard["path"]))
        if "stopping_kernel"in guard:result.extend(Path(p)for p in guard["stopping_kernel"]["artifacts"])
    # The explicit owner polynomial DSO and its receipts remain pinned even
    # when this particular body group uses the Python reference implementation.
    result.extend(p for p in(PROJECT/'qualification/build').iterdir()if p.is_file()and p.suffix in('.so','.json'))
    if configuration.guard_backend=='native_numeric_v1':
        from teleop_v2.body_numeric_guard import artifact_paths,load
        load();result.extend(artifact_paths()[:2])
    return tuple(sorted(set(result)))


def validate_manifest(path,configuration,manifest):
    if type(manifest)is not dict or type(manifest.get('files'))is not dict:
        raise ValueError('body_qualification_input_manifest_required')
    for source in required_inputs(path,configuration):
        if manifest['files'].get(str(source))!=hashlib.sha256(source.read_bytes()).hexdigest():
            raise ValueError('complete_body_input_not_pinned:'+str(source))


def modes(runtime):
    return ({name:runtime.body.mode(name)for name in('left','right','head','torso','steering')}|
        {'wheels':runtime.wheels.reference.mode})if isinstance(runtime,BodyRuntime) else {
        side:runtime.references[side].mode for side in('left','right')}


def shutdown_rest(runtime,observation):
    if isinstance(runtime,BodyRuntime):return runtime.at_rest(observation.sample_ns)
    import numpy as np
    return bool(all(runtime.references[side].mode=='hold'for side in('left','right'))and
        np.all(abs(observation.arm_velocity)<=runtime.profile.raw['stationary_velocity_rad_s'])and
        np.all(abs(observation.arm_acceleration)<=runtime.profile.raw['stationary_acceleration_rad_s2'])and
        (runtime.neck is None or runtime.neck.at_rest(observation.sample_ns)))


def shutdown_deadline_ns(runtime):
    # Cleanup allowance includes measured-rest observation and scheduling. It
    # does not change any per-axis/root/wheel measured braking acceptance gate.
    return 2_500_000_000 if isinstance(runtime,BodyRuntime) else 1_000_000_000


def motion_guard_binding(path,configuration):
    raw=json.loads(Path(path).read_text());binding=raw.get("motion_guard")
    if configuration.motion_policy=="certified_segments_v1":
        if binding is not None:raise ValueError("unexpected_legacy_motion_guard")
        return None
    if (type(binding)is not dict or set(binding)not in({"path","sha256"},{"path","sha256","stopping_kernel"})or
            type(binding["path"])is not str or type(binding["sha256"])is not str or
            re.fullmatch("[0-9a-f]{64}",binding["sha256"])is None):
        raise ValueError("explicit_pinned_motion_guard_required")
    p=Path(binding["path"]).resolve()
    if hashlib.sha256(p.read_bytes()).hexdigest()!=binding["sha256"]:raise ValueError("motion_guard_digest_changed")
    selected=dict(path=str(p),sha256=binding["sha256"])
    if "stopping_kernel"in binding:
        from teleop_v2.guard_launch import validated_kernel_pin
        selected["stopping_kernel"]=validated_kernel_pin(binding["stopping_kernel"])
    return selected
