"""Hash-pinned, pre-start SDK owner attachment candidate, never a robot factory.

This module imports no Feather SDK and executes no lifecycle calls. Attachment
must occur before an owner is constructed, so future SDK writer/arm callbacks
capture the wrappers. It supplies a real serialization point and source-expiry
guard in the actual SDK execution path. It does not invent swept-path/effort or
physical stopping acceptance, and does not make Python a firmware watchdog.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass
import functools
import gc
import hashlib
import inspect
import math
from pathlib import Path
import threading
import time

from .site_contract import number


SOURCE_HASHES={
    "arms":"dbcda734f1e77ff14ef47fe2a4695038703b3b181b86faaa5c288773ce07ca07",
    "telemetry":"3b0ec44972424feda5bc4f0eb448bcfc938488e56f62c6d07da14ea1d5a3b562",
    "robot":"0f07a357ef8cabc784bfe288fd0ec1c3b74d19530b34b594ac36c523318f1a04",
}


def verify_sources(paths):
    if set(paths)!=set(SOURCE_HASHES):
        raise ValueError("Exact reviewed arms, telemetry and robot sources required")
    result={name:hashlib.sha256(Path(path).read_bytes()).hexdigest() for name,path in paths.items()}
    if result!=SOURCE_HASHES:
        raise ValueError("Installed SDK source differs from reviewed owner attachment")
    return result


def _method_origin(cls,name,path):
    method=inspect.unwrap(getattr(cls,name))
    source=inspect.getsourcefile(method)
    if source is None or Path(source).resolve()!=Path(path).resolve():
        raise ValueError("SDK method has another origin: "+cls.__name__+"."+name)
    return method


def _vectors(arm):
    names=("current_position","current_velocity","current_acceleration")
    values={name:[number(v) for v in getattr(arm._ruckig_input,name)] for name in names}
    for name,field in (("max_velocity","_ruckig_max_velocity"),
                       ("max_acceleration","_ruckig_max_acceleration"),("max_jerk","_ruckig_max_jerk")):
        values[name]=[number(v) for v in getattr(arm,field)]
    if any(len(v)!=7 for v in values.values()) or any(v<=0 for name in ("max_velocity","max_acceleration","max_jerk") for v in values[name]):
        raise ValueError("Require seven finite SDK P/V/A values and positive native caps")
    return values


def planner_digest(arm):
    import json
    state=_vectors(arm)
    def numbers(value):
        if hasattr(value,"tolist"):value=value.tolist()
        if isinstance(value,(tuple,list)):return [numbers(v) for v in value]
        return number(value)
    state.update(gravity=numbers(arm._gravity),manual_targets=numbers(arm._manual_targets),
                 mode=str(getattr(arm._control_mode,"value",arm._control_mode)),
                 frequency_hz=number(arm.config.operating_frequency))
    return hashlib.sha256(json.dumps(state,sort_keys=True,allow_nan=False).encode()).hexdigest()


@dataclass(frozen=True)
class NativeBrakingProposal:
    """Native math only. Source state, sampling and clearance are separate."""
    arm: object
    planner_sha256: str
    trajectory: object
    continuous_stop_s: float
    nominal_command_stop_s: float
    end_position: tuple
    native_velocity_interface: object
    native_position_interface: object


def native_braking_proposal(arm, api):
    """Calculate a preview from the exact executing SDK P/V/A and native caps.

    The separate Ruckig instance computes a preview only. Execution continues in
    the original SDK instance; neither position/velocity/acceleration nor gains
    or gravity are reset. Nominal stop rounds to the SDK's configured cadence,
    and still excludes unknown scheduling, transport and physical motor delay.
    """
    state=_vectors(arm)
    if getattr(arm._control_mode,"value",arm._control_mode)!="targets":
        raise ValueError("Native braking attachment supports SDK target mode only")
    period=1./number(arm.config.operating_frequency)
    if period<=0:raise ValueError("Invalid SDK execution frequency")
    ip=api.InputParameter(7)
    for name,value in state.items():setattr(ip,name,value)
    # Preserve optional native restrictions that affect braking.
    for name in ("min_velocity","min_acceleration","enabled","synchronization",
                 "duration_discretization","per_dof_control_interface","per_dof_synchronization"):
        if hasattr(arm._ruckig_input,name):
            setattr(ip,name,copy.copy(getattr(arm._ruckig_input,name)))
    if getattr(arm._ruckig_input,"intermediate_positions",[]) or getattr(arm._ruckig_input,"per_dof_control_interface",None) is not None:
        raise ValueError("Intermediate-waypoint SDK planning is not qualified by this attachment")
    ip.control_interface=api.ControlInterface.Velocity
    if hasattr(ip,"per_dof_control_interface"):
        ip.per_dof_control_interface=None
    ip.target_velocity=[0.]*7;ip.target_acceleration=[0.]*7
    trajectory=api.Trajectory(7)
    result=api.Ruckig(7,period).calculate(ip,trajectory)
    if int(result)<0:raise ValueError("Native SDK braking preview rejected")
    duration=number(trajectory.duration)
    nominal=math.ceil(max(0.,duration/period-1e-12))*period
    end=tuple(number(v) for v in trajectory.at_time(duration)[0])
    return NativeBrakingProposal(arm,planner_digest(arm),trajectory,duration,nominal,end,
                                api.ControlInterface.Velocity,api.ControlInterface.Position)


class SDK020OwnerTransactions:
    """Mechanical SDK hooks; actual site/path/stop admission remains required.

    Public installation validates reviewed SDK sources and actual method file
    origins, refuses pre-existing SDK objects/PID, then wraps SDK class methods
    before construction. There is one shared RLock for telemetry writers and
    complete native arm execution/target transactions, including motor writes.
    This deliberately exposes writer blocking as a qualification tradeoff.

    Expiry runs in each native execution callback, independently of network/app
    tick(). A qualified admission callback must validate the coupled braking
    proposals and real state/geometry/effort/time budgets before they execute.
    Missing or failed admission latches a fault; no home/disable/freeze fallback
    is substituted. Do not start hardware with those missing safeguards.
    """
    def __init__(self, *, clock=time.monotonic, braking_api=None, admit_braking=None,
                 maximum_stopping_s=None, admit_targets=None,guard_latency_s=None,
                 command_delivery_bound_s=None):
        self.lock=threading.RLock()
        self.clock=clock;self.braking_api=braking_api;self.admit_braking=admit_braking
        self.admit_targets=admit_targets
        self.maximum_stopping_s=maximum_stopping_s
        self.guard_latency_s=guard_latency_s
        self.command_delivery_bound_s=command_delivery_bound_s
        for value in (guard_latency_s,command_delivery_bound_s):
            if value is not None and number(value)<0:raise ValueError("Negative native timing bound")
        if maximum_stopping_s is not None and not 0<number(maximum_stopping_s)<=.175:
            raise ValueError("Stopping budget must be explicit and no greater than175ms")
        self.arms=();self.deadline=None;self.brake_start=None;self.fault=None
        self._originals=[];self._types=();self._braking=False
        self._native_scope=threading.local();self._native_arms=set()

    def install_before_start(self, telemetry_type,arm_type,group_type,*,source_paths,owner_pid_path):
        verified_sources=verify_sources(source_paths)
        pid_path=Path(owner_pid_path)
        if pid_path.exists() and pid_path.read_text().strip():
            raise RuntimeError("SDK owner PID remains; review ownership before attachment")
        expected=((telemetry_type,"update_telemetry","telemetry"),
                  (arm_type,"_thread_step","arms"),(arm_type,"_control_ruckig","arms"),
                  (arm_type,"set_targets","arms"),(group_type,"set_targets","arms"))
        lifecycle=("_initialize","enable","disable","home","freeze","clean_parameters","set_control_mode","recalibrate")
        expected+=tuple((cls,name,"arms") for cls in (arm_type,group_type) for name in lifecycle if hasattr(cls,name))
        for cls,name,source in expected:_method_origin(cls,name,source_paths[source])
        types=(telemetry_type,arm_type,group_type)
        if any(isinstance(obj,types) for obj in gc.get_objects()):
            raise RuntimeError("SDK objects already exist; callback attachment is not pre-start")
        self._attach_types(telemetry_type,arm_type,group_type)
        self._verified_sources=verified_sources
        self._verified_paths={name:Path(path).resolve() for name,path in source_paths.items()}

    def _attach_types(self,telemetry_type,arm_type,group_type):
        """Low-level test seam. It does not perform SDK source/ownership admission."""
        if self._originals:raise RuntimeError("Owner attachment already installed")
        expected=((telemetry_type,"update_telemetry"),(arm_type,"_thread_step"),
                  (arm_type,"_control_ruckig"),(arm_type,"set_targets"),(group_type,"set_targets"))
        for cls,name in expected:
            if not callable(getattr(cls,name,None)):
                raise ValueError("Missing native SDK method: "+name)
            if getattr(cls,"_quest_owner_attachment",None) is not None:
                raise RuntimeError("Another owner attachment exists")
        self._types=(telemetry_type,arm_type,group_type)
        for cls,name in expected:
            original=getattr(cls,name)
            def wrap(method,label):
                @functools.wraps(method)
                def call(obj,*args,**kwargs):
                    with self.lock:
                        receivers=getattr(self._native_scope,"receivers",())
                        native=(id(obj) in receivers or
                                id(getattr(self,"_owner_group",None)) in receivers and obj in self.arms)
                        if label=="_control_ruckig" and id(obj) not in self._native_arms:
                            if self.deadline is None and not self._braking:
                                raise RuntimeError("Native execution has no admitted target or lifecycle origin")
                            self.poll_expiry()
                        if label=="set_targets" and self.fault and not native:
                            raise RuntimeError("Owner transaction fault latched: "+self.fault)
                        if label=="set_targets" and not native:
                            if self.deadline is None or number(self.clock())>=self.deadline or not callable(self.admit_targets):
                                raise RuntimeError("Actual target admission and fresh source expiry required")
                            names=("positions","max_velocities","max_accelerations","max_jerks","kps","kds",
                                   "target_velocities","target_accelerations","additional_torques")
                            parameters=dict(zip(names,args));parameters.update(kwargs)
                            from .sdk020_bridge import digest
                            original_digest=digest(parameters)
                            before=tuple(planner_digest(arm) for arm in self.arms)
                            # Group dispatch already holds one transaction and
                            # validates the coupled payload once. Nested arm
                            # setters must not revalidate incomplete subsets.
                            dispatch=getattr(self._native_scope,"dispatch",False)
                            if not dispatch:
                                admitted=self.admit_targets(parameters,self.deadline)
                                if inspect.isawaitable(admitted):
                                    if inspect.iscoroutine(admitted):admitted.close()
                                    raise TypeError("Target admission must be synchronous")
                                if admitted is not None:
                                    raise TypeError("Target admission must validate or raise")
                                if digest(parameters)!=original_digest or before!=tuple(planner_digest(arm) for arm in self.arms):
                                    raise ValueError("Native targets/planner changed during admission")
                                if number(self.clock())>=self.deadline:
                                    raise ValueError("Target admission exhausted source expiry")
                        # Restore the same native position interface after an admitted
                        # goal; no current P/V/A or motor gain is reset.
                        positions=kwargs.get("positions",args[0] if args else None)
                        if label=="set_targets" and positions is not None and self._braking:
                            if self.deadline is None and not native:
                                raise RuntimeError("Fresh admitted source deadline required after braking")
                            for arm in self.arms:
                                arm._ruckig_input.control_interface=self.braking_api.ControlInterface.Position
                            self._braking=False
                        dispatch=getattr(self._native_scope,"dispatch",False)
                        grouped=label=="set_targets" and hasattr(obj,"left_arm") and hasattr(obj,"right_arm")
                        if grouped:self._native_scope.dispatch=True
                        try:return method(obj,*args,**kwargs)
                        finally:self._native_scope.dispatch=dispatch
                return call
            setattr(cls,name,wrap(original,name))
            self._originals.append((cls,name,original))
        for cls in self._types:setattr(cls,"_quest_owner_attachment",self)
        # Native initialization/home waits for feedback. Never hold the writer
        # lock across these entire methods. Provenance is local to their actual
        # calling thread and receiver; it cannot be asserted by network packets.
        lifecycle=("_initialize","enable","disable","home","freeze","clean_parameters","set_control_mode","recalibrate")
        for cls in (arm_type,group_type):
            for name in lifecycle:
                original=getattr(cls,name,None)
                if not callable(original):continue
                def native_wrapper(method):
                    @functools.wraps(method)
                    def native(obj,*args,**kwargs):
                        grouped=hasattr(obj,"left_arm") and hasattr(obj,"right_arm")
                        with self.lock:
                            if self.deadline is not None and not grouped:
                                raise RuntimeError("Single-arm native lifecycle cannot overlap teleop")
                            if grouped:
                                self._native_arms.update(id(arm) for arm in (obj.left_arm,obj.right_arm) if arm is not None)
                                self.deadline=None
                            else:self._native_arms.add(id(obj))
                        stack=getattr(self._native_scope,"receivers",())
                        self._native_scope.receivers=stack+(id(obj),)
                        try:return method(obj,*args,**kwargs)
                        finally:self._native_scope.receivers=stack
                    return native
                setattr(cls,name,native_wrapper(original))
                self._originals.append((cls,name,original))

    def register_group(self,group):
        """Bind constructed owner objects without initialize/enable/commands."""
        with self.lock:
            if not self._originals:raise RuntimeError("Install callbacks before owner construction")
            arms=tuple(getattr(group,side+"_arm",None) for side in ("left","right"))
            if any(arm is None for arm in arms):raise ValueError("Both actual SDK arms required")
            for arm in arms:_vectors(arm)
            if self.arms and self.arms!=arms:raise RuntimeError("Another robot group already bound")
            self.arms=arms
            self._owner_group=group

    def install_source_expiry(self,deadline_s,*,validated_brake_start_s):
        """Call only in actual exact-path admission, before native targets.

        This installs expiry, not a path or physical qualification receipt.
        """
        with self.lock:
            if self.fault:raise RuntimeError("Owner transaction fault latched")
            if (not self.arms or self.braking_api is None or not callable(self.admit_braking)
                    or self.maximum_stopping_s is None or self.guard_latency_s is None or self.command_delivery_bound_s is None):
                raise RuntimeError("Native braking API, coupled admission and approved stopping budget missing")
            now=number(self.clock());deadline=number(deadline_s);start=number(validated_brake_start_s)
            if not now<deadline<=now+.250:raise ValueError("Expired or relaxed source expiry")
            needed=self._braking_completion_lead()
            if not now<=start<=deadline-needed:
                raise ValueError("Validated brake start cannot complete before source expiry")
            self.deadline=deadline
            self.brake_start=start
            self._native_arms.clear()

    def _braking_completion_lead(self):
        proposals=tuple(native_braking_proposal(arm,self.braking_api) for arm in self.arms)
        if len(proposals)!=2:raise ValueError("Coupled native braking requires both arms")
        period=max(1./number(arm.config.operating_frequency) for arm in self.arms)
        guard=number(self.guard_latency_s);delivery=number(self.command_delivery_bound_s)
        if guard<period:raise ValueError("Guard latency excludes the native execution cadence")
        needed=max(p.nominal_command_stop_s for p in proposals)+guard+delivery
        if needed>number(self.maximum_stopping_s):
            raise ValueError("Native braking plus guard/delivery exceeds finite stopping budget")
        return needed

    def poll_expiry(self):
        """Native-step guard; not a firmware or blocked-process guarantee."""
        with self.lock:
            if self.fault:
                # A latched admission failure must not suppress an already
                # admitted native braking sequence. New targets stay blocked.
                if self._braking:return False
                raise RuntimeError("Owner transaction fault latched: "+self.fault)
            if self.deadline is None:return False
            try:
                now=number(self.clock())
                needed=self._braking_completion_lead()
                # The exact moving-path validator supplies an early start for
                # future accelerating states. This current-state check can
                # make that start earlier, never extend it or the deadline.
                start=min(self.brake_start,self.deadline-needed)
                if now+needed>self.deadline:
                    # Attempt only the still-admitted bounded stop, then latch
                    # the missed completion contract. Do not extend expiry or
                    # report it as a successful deadline-qualified segment.
                    self._apply_braking("source_completion_budget_exhausted")
                    self.fault="source_completion_budget_exhausted"
                    return True
                expired=now>=start
            except Exception:
                if self.fault:raise
                expired=True
            if not expired:return False
            self._apply_braking("source_expiry")
            return True

    def bounded_stop(self,reason):
        with self.lock:self._apply_braking(reason)

    def _apply_braking(self,reason):
        try:
            if self.braking_api is None or not callable(self.admit_braking) or self.maximum_stopping_s is None:
                raise RuntimeError("Qualified native coupled braking admission missing")
            proposals=tuple(native_braking_proposal(arm,self.braking_api) for arm in self.arms)
            if len(proposals)!=2 or self._braking_completion_lead()>self.maximum_stopping_s:
                raise ValueError("Native SDK cadence/braking exceeds finite stopping budget")
            admitted=self.admit_braking(proposals,reason)
            if inspect.isawaitable(admitted):
                if inspect.iscoroutine(admitted):admitted.close()
                raise TypeError("Braking admission must complete synchronously")
            if admitted is not None:
                raise TypeError("Braking admission must validate or raise, never return a receipt flag")
            if any(planner_digest(p.arm)!=p.planner_sha256 for p in proposals):
                raise ValueError("Executing native planner changed during braking admission")
            for proposal in proposals:
                arm=proposal.arm
                arm._ruckig_input.control_interface=proposal.native_velocity_interface
                arm._ruckig_input.target_velocity=[0.]*7
                arm._ruckig_input.target_acceleration=[0.]*7
                arm._ruckig_target_velocities[:]=[0.]*7
                arm._ruckig_target_accelerations[:]=[0.]*7
            self.deadline=None;self.brake_start=None;self._braking=True
        except Exception:
            self.fault="native_braking_unavailable_or_unadmitted"
            raise

    def state(self):
        with self.lock:
            return dict(installed=bool(self._originals),registered_arms=len(self.arms),
                        deadline_s=self.deadline,validated_brake_start_s=self.brake_start,
                        braking=self._braking,fault=self.fault,
                        execution_qualified=False,
                        limitations=("real swept/effort/uncertainty admission and physical stop acceptance required",
                                     "serialized writer can block while validation or motor transport holds lock",
                                     "native-step expiry cannot run if SDK/Python/process stalls",
                                     "native separate arm phases and firmware expiry still need site qualification"))

    def restore_before_start(self):
        """Restore only before any SDK objects exist. Never alter a live owner."""
        if self._types and any(isinstance(obj,self._types) for obj in gc.get_objects()):
            raise RuntimeError("SDK objects exist; do not restore callbacks in a live owner")
        for cls,name,original in reversed(self._originals):setattr(cls,name,original)
        for cls in self._types:delattr(cls,"_quest_owner_attachment")
        self._originals=[];self._types=()
