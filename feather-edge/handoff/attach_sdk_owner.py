"""Integration function for Feather's approved existing robot process.

No CLI, robot construction, enable, home, SDK import or environment mutation.
Actual owner hooks must be reviewed/qualified on the installed 0.2.0 build.
Do not call this example from an unqualified process with physical commands.
"""
from feather_teleop_ajux.sdk020_bridge import SDK020FeedbackReader,SDK020JointBridge


def attach(robot, profile, *, parameters, source_clock, writer_shared_lock,
           observed_status, sdk_version, sdk_source_sha256, execution_limits,
           prepare_exact_path_and_expiry, bounded_stop):
    # Names come from the actual SDK-configured motor map, not guessed attributes.
    motors = {j.motor:robot.actuators_by_name[j.motor] for j in profile.joints}
    reader = SDK020FeedbackReader(profile,motors,parameters,source_clock,writer_shared_lock,observed_status)
    return SDK020JointBridge(reader,robot.arms_system,sdk_version=sdk_version,
                            sdk_source_sha256=sdk_source_sha256,limits=execution_limits,
                            prepare=prepare_exact_path_and_expiry,bounded_stop=bounded_stop)


def attach_cartesian(robot, profile, *, urdf, tcp_bindings=None, parameters,
                     source_clock, writer_shared_lock, observed_status,
                     sdk_version, sdk_source_sha256, execution_limits,
                     prepare_exact_path_and_expiry, bounded_stop,
                     non_arm_observer, owner_capabilities=None, tool_profile=None,
                     execution_requested=False, clock=None):
    """Callable bootstrap inside a reviewed sole owner, defaulting to shadow.

    The owner supplies real writer-shared locking, exact native planner/expiry
    admission, bounded stop and observed qualifications. No hook is invented
    here. Installed stock SDK source does not expose the complete set. Do not
    call this with reader-only locks, placeholder predicates or guessed limits.
    This function never constructs a FeatherRobot or calls its lifecycle.
    """
    import time
    from feather_teleop_ajux.arm_kinematics import ArmKinematics
    from feather_teleop_ajux.sdk020_runtime import SDK020CartesianRuntime

    hooks=dict(prepare_exact_path_and_expiry=prepare_exact_path_and_expiry,
               bounded_stop=bounded_stop,observed_status=observed_status,
               non_arm_observer=non_arm_observer)
    missing=[name for name,value in hooks.items() if not callable(value)]
    if execution_requested and not callable(owner_capabilities):
        missing.append('owner_capabilities')
    if writer_shared_lock is None:missing.append('actual telemetry writer-shared lock')
    if missing:
        raise RuntimeError('Physical owner binding unavailable: '+', '.join(missing))
    if tool_profile is not None:
        if tcp_bindings is not None:raise ValueError('Select tool profile or raw TCP bindings, not both')
        kinematics=tool_profile.kinematics(profile,urdf,require_site_approval=execution_requested)
    else:
        kinematics=ArmKinematics(profile,urdf,tcp_bindings)
    bridge=attach(robot,profile,parameters=parameters,source_clock=source_clock,
                  writer_shared_lock=writer_shared_lock,observed_status=observed_status,
                  sdk_version=sdk_version,sdk_source_sha256=sdk_source_sha256,
                  execution_limits=execution_limits,prepare_exact_path_and_expiry=prepare_exact_path_and_expiry,
                  bounded_stop=bounded_stop)
    selected_clock=clock if clock is not None else time.monotonic
    bridge.clock=selected_clock
    return SDK020CartesianRuntime(bridge,kinematics,non_arm_observer,
                                  owner_capabilities=owner_capabilities,
                                  execution_requested=execution_requested,clock=selected_clock)
