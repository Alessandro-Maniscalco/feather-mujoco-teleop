"""SDK 0.2.0 identity/parameter binding without construction or motor calls.

Saved config is read as AST, never imported. Existing owner objects are inspected
through data attributes only. This supplies factual bindings, not guessed model
zero/signs, source-clock proof or physical acceptance.
"""
from __future__ import annotations

import ast
from dataclasses import dataclass
import hashlib
from pathlib import Path
from types import MappingProxyType

from .site_contract import number


FEEDBACK_CODES={"position":("FB_POSITION",50),"velocity":("FB_VELOCITY",51),
                "effort":("FB_TORQUE",52),"errors":("FB_ERRORS",54),
                "mode":("FB_MODE",55),"shared_timestamp":("FB_FEEDBACK_TS",56)}


@dataclass(frozen=True)
class NativeArmBinding:
    joint_name: str
    motor_name: str
    side: str
    motor: object
    parameters: object
    configured_direction: int
    calibration_observed: bool
    sdk_homing_offset: float
    calibrated_range: tuple
    configured_limits: object


def _enum_parameters(motor):
    parameters={}
    for field,(name,code) in FEEDBACK_CODES.items():
        value=getattr(motor.PARAMS,name,None)
        if value is None or getattr(value,"name",None)!=name or int(value)!=code:
            raise ValueError("Installed SDK 0.2.0 parameter differs: "+name)
        parameters[field]=value
    return MappingProxyType(parameters)


def inspect_existing_arm_bindings(robot):
    """Read existing configuration/calibration attributes, never feedback I/O.

    The SDK's configured direction and homing offset are reported for review;
    they are already forwarded to Teensy. They are never used here as a second
    transformation of SDK angles. No JointMap is synthesized by this function.
    """
    bindings=[]
    for side in ("left","right"):
        arm=getattr(robot.arms_system,side+"_arm",None)
        if arm is None or len(arm.motor_order)!=7 or arm.config.side!=side:
            raise ValueError("Exactly two configured seven-motor SDK arms required")
        for motor in arm.motor_order:
            config=motor.config
            joint=config.urdf_joint_name;name=config.name
            if not isinstance(joint,str) or not joint or not isinstance(name,str) or not name or motor.name!=name:
                raise ValueError("Missing or inconsistent actual motor/URDF identity")
            if robot.actuators_by_name.get(name) is not motor:
                raise ValueError("Arm motor differs from the actual owner map")
            if type(config.direction) is not int or config.direction not in (-1,1):
                raise ValueError("Missing actual configured motor direction")
            state=motor.calibration_state
            if type(state.calibrated) is not bool:
                raise ValueError("Calibration observation missing")
            bounds=tuple(number(v) for v in state.calibrated_angle_range)
            if len(bounds)!=2 or not bounds[0]<bounds[1]:
                raise ValueError("SDK calibrated interval invalid")
            limits={field:number(getattr(config,field)) for field in
                    ("max_velocity","max_acceleration","max_jerk","max_torque")}
            if any(value<=0 for value in limits.values()):
                raise ValueError("SDK configured limits invalid")
            bindings.append(NativeArmBinding(joint,name,side,motor,_enum_parameters(motor),
                config.direction,state.calibrated,number(state.homing_offset),bounds,MappingProxyType(limits)))
    if len({b.joint_name for b in bindings})!=14 or len({b.motor_name for b in bindings})!=14:
        raise ValueError("Duplicate actual joint or motor binding")
    return tuple(bindings)


def reader_bindings(bindings,profile):
    """Connect exact profile identities to the existing SDK objects/enums.

    Profile residual sign/zero and approved operational limits remain explicit
    caller-supplied values. No SDK direction/offset is applied again.
    """
    actual={b.joint_name:b for b in bindings}
    if set(actual)!={joint.name for joint in profile.joints}:
        raise ValueError("Site profile joints differ from installed SDK configuration")
    motors={};parameters={}
    for joint in profile.joints:
        binding=actual[joint.name]
        if joint.motor!=binding.motor_name or joint.side!=binding.side:
            raise ValueError("Site profile identity differs from installed SDK")
        caps=binding.configured_limits
        if (joint.velocity>caps['max_velocity'] or joint.acceleration>caps['max_acceleration'] or
                joint.jerk>caps['max_jerk'] or joint.effort>caps['max_torque']):
            raise ValueError("Site operational limits exceed installed SDK caps")
        if not binding.calibration_observed:
            raise ValueError("SDK motor calibration is not observed")
        motor_bounds=sorted((joint.to_motor(joint.lower),joint.to_motor(joint.upper)))
        if motor_bounds[0]<binding.calibrated_range[0] or motor_bounds[1]>binding.calibrated_range[1]:
            raise ValueError("Site operational interval exceeds actual calibrated SDK interval")
        motors[joint.motor]=binding.motor
        parameters[joint.motor]=MappingProxyType({field:binding.parameters[field] for field in ('position','velocity','effort')})
    return MappingProxyType(motors),MappingProxyType(parameters)


def inspect_saved_arm_config(path):
    """Extract only static motor/URDF identities; preserve other expressions.

    No imported SDK, helper call, config execution or calibration assumption.
    Unknown arithmetic/default values stay expressions, never guessed limits.
    """
    raw=Path(path).read_bytes();source=raw.decode();tree=ast.parse(source)
    declarations=[n.value for n in tree.body if isinstance(n,ast.Assign)
                  and any(isinstance(t,ast.Name) and t.id=='arms_system_config' for t in n.targets)]
    if len(declarations)!=1 or not isinstance(declarations[0],ast.Call):
        raise ValueError("One static arms_system_config declaration required")
    arms={kw.arg:kw.value for kw in declarations[0].keywords}
    result=[]
    for side in ('left','right'):
        arm=arms.get(side+'_arm')
        if not isinstance(arm,ast.Call):raise ValueError("Missing configured arm: "+side)
        for kw in arm.keywords:
            if kw.arg is None:raise ValueError("Dynamic arm config keyword expansion unsupported")
            if not kw.arg.endswith('_motor'):continue
            if not isinstance(kw.value,ast.Call):raise ValueError("Unsupported motor config declaration")
            fields={k.arg:k.value for k in kw.value.keywords}
            name=ast.literal_eval(fields['name']);joint=ast.literal_eval(fields['urdf_joint_name'])
            motor_id=ast.literal_eval(fields['id'])
            if not isinstance(name,str) or not isinstance(joint,str) or type(motor_id) is not int:
                raise ValueError("Literal motor identity required")
            result.append(dict(side=side,motor=name,joint=joint,motor_id=motor_id,
                               configured_direction_expression=ast.get_source_segment(source,fields['direction']) if 'direction' in fields else None,
                               range_expression=ast.get_source_segment(source,fields['angle_range']),
                               velocity_expression=ast.get_source_segment(source,fields['max_velocity']) if 'max_velocity' in fields else None,
                               residual_model_sign=None,residual_model_zero=None))
    if len(result)!=14 or len({v['motor'] for v in result})!=14 or len({v['joint'] for v in result})!=14:
        raise ValueError("Require fourteen unique static arm identities")
    return dict(source_sha256=hashlib.sha256(raw).hexdigest(),bindings=result,
                execution_qualified=False,configuration_executed=False)


def inspect_native_clock_bound(comms_manager,now_s):
    """Estimate existing SDK Cristian bound without sending clock messages.

    The actual fields are on _teensy_handler, not CommsManager. This observation
    is explicitly unqualified because the stock clock-field writer is not
    covered by the telemetry lock. It is not a ClockMapping or a unit proof.
    """
    handler=comms_manager._teensy_handler
    if handler._clocks_have_been_synced is not True:
        raise ValueError("Native Teensy clock synchronization not observed")
    now=number(now_s);last=number(handler._last_clock_sync);bound=number(handler._last_clock_sync_bound)
    drift=number(handler.config.teensy_expected_clock_drift_ns)*1e-9
    if last>now or bound<0 or drift<0:raise ValueError("Invalid native clock observation")
    return dict(observed_sync_s=last,observed_bound_s=bound,
                drift_bound_s=max(0.,now-last)*drift,uncertainty_estimate_s=bound+max(0.,now-last)*drift,
                source_unit_verified=False,coherence_qualified=False,
                note="Atomically export clock-writer state and confirm timestamp units before motion admission")


def derive_native_arm_profile(robot,approved_urdf,*,sdk_source_paths,timestamp_proof,
                              operational_caps,feedback_bounds):
    """Derive the native SDK-model convention, not physical calibration acceptance.

    The pinned SDK writes native cached angles directly into its own mapped
    Pinocchio joints. The pinned firmware already applies direction and homing.
    For the identical SDK URDF, residual sign+1/zero0 follows from those sources.
    Physical axis/TCP/model agreement and loaded-model acceptance remain pending.
    Every operational derivative/effort and timing bound is explicit caller data.
    """
    import xml.etree.ElementTree as ET
    from .sdk020_owner import verify_sources
    from .sdk020_clock import NativeTimestampProof
    from .site_contract import JointMap,SiteProfile
    verify_sources(sdk_source_paths)
    if not isinstance(timestamp_proof,NativeTimestampProof):
        raise ValueError("Pinned native calibrated-frame firmware source proof required")
    approved=Path(approved_urdf).read_bytes()
    sdk_model=Path(robot.config.urdf_path).read_bytes()
    if approved!=sdk_model:
        raise ValueError("Candidate URDF differs from the SDK's own model source")
    bindings=inspect_existing_arm_bindings(robot)
    names={b.joint_name for b in bindings}
    if set(operational_caps)!=names:
        raise ValueError("Explicit operational caps required for every native model joint")
    required_caps={'velocity','acceleration','jerk','effort'}
    required_bounds={'maximum_observation_age_s','maximum_clock_uncertainty_s',
                     'maximum_field_skew_s','maximum_joint_skew_s'}
    if set(feedback_bounds)!=required_bounds:
        raise ValueError("Explicit complete site feedback bounds required")
    model_joints={joint.attrib['name']:joint for joint in ET.fromstring(approved).findall('joint')}
    joints=[]
    for binding in bindings:
        if set(operational_caps[binding.joint_name])!=required_caps:
            raise ValueError("Explicit derivative/effort caps required")
        model_joint=model_joints.get(binding.joint_name)
        if model_joint is None or model_joint.attrib['type'] not in ('revolute','continuous'):
            raise ValueError("Native arm model joint identity/type differs")
        low,high=binding.calibrated_range
        configured=tuple(number(v) for v in binding.motor.config.angle_range)
        if len(configured)!=2 or not configured[0]<configured[1]:raise ValueError("Configured native range invalid")
        low=max(low,configured[0]);high=min(high,configured[1])
        if model_joint.attrib['type']=='revolute':
            limit=model_joint.find('limit')
            if limit is None:raise ValueError("Native revolute model limits missing")
            low=max(low,number(limit.attrib['lower']));high=min(high,number(limit.attrib['upper']))
        caps=operational_caps[binding.joint_name]
        joints.append(JointMap(binding.joint_name,binding.motor_name,binding.side,1,0.,low,high,
                               caps['velocity'],caps['acceleration'],caps['jerk'],caps['effort']))
    profile=SiteProfile('0.2.0',hashlib.sha256(approved).hexdigest(),tuple(joints),**feedback_bounds)
    reader_bindings(bindings,profile)
    return dict(profile=profile,mapping_basis='pinned native calibrated feedback -> identical SDK URDF q',
                residual_mapping_derived=True,physical_signed_axes_accepted=False,
                physical_loaded_model_and_tcp_accepted=False,execution_qualified=False)


def torso_height_model_coordinate(height_mm,*,minimum_height_mm,maximum_height_mm,
                                  matched_top_joint_m,model_lower_m,model_upper_m,
                                  endpoint_uncertainty_m):
    """Source-only millimetre height -> prismatic coordinate with explicit top.

    SDK height is from the bottom; URDF TwC is not height/1000 and neutral zero
    can be outside its limits. The top correspondence must be measured/accepted
    separately. Range-rounding projection is exposed as model uncertainty,
    never silently used to relax a command or declare physical registration.
    """
    height=number(height_mm);minimum=number(minimum_height_mm);maximum=number(maximum_height_mm)
    top=number(matched_top_joint_m);low=number(model_lower_m);high=number(model_upper_m)
    tolerance=number(endpoint_uncertainty_m)
    if not minimum<maximum or not low<high or tolerance<0 or not low<=top<=high:
        raise ValueError("Explicit valid torso endpoint/model bounds required")
    if not minimum<=height<=maximum:raise ValueError("Observed torso height outside configured range")
    raw=top+(height-maximum)/1000.
    bottom=top+(minimum-maximum)/1000.
    if bottom<low-tolerance or top>high+tolerance:
        raise ValueError("SDK torso endpoints exceed URDF without accepted endpoint uncertainty")
    projected=max(low,min(high,raw))
    return dict(position_m=projected,raw_model_position_m=raw,
                projection_uncertainty_m=abs(projected-raw),
                physical_top_correspondence_accepted=False,execution_qualified=False)
