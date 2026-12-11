"""Rhoda MuJoCo owner: target rejection, joint limits and local Hold."""
from collections import deque
from dataclasses import replace,dataclass
from pathlib import Path
from functools import cached_property
import json,hashlib,sys
from native_execution import NativeExecution,IX as IX_NATIVE,execution_paths
from native_driver.sdk import prepare as prepare_native_execution
import time
import mujoco
import numpy as np
from teleop_v2.actions import ActionDispatcher,DirectSelectionWitness
from teleop_v2.body_configuration import BodyConfiguration
from rhoda_guard import RhodaJointGuard
from teleop_v2.body_plant import BodyPlant
from teleop_v2.wheel_geometry import POLICY
from teleop_v2.body_groups import GROUPS, INDICES
from teleop_v2.body_head import BodyHead
from teleop_v2.body_inputs import BodyInputGate, BodyInputPolicy
from teleop_v2.body_operations import BodyOperations
from teleop_v2.body_drive import BaseKinematics
from teleop_v2.domain import Supervisor, SourceTime, Observation, MotionMode, INPUT_LIFETIME_NS
from teleop_v2.media import CaptureRegistry
from teleop_v2.motion import JointState
from teleop_v2.target_references import TargetBodyReferences, TargetWheelReferences
from teleop_v2.ik_targets import ik_target_factory
from teleop_v2.target_rejection import TargetValidator, TargetLimits
from teleop_v2.workers import LatestWorker, Job, Result
from collision import ModeledCollision, CollisionResult
from collision_monitor import CollisionMonitor, geometry_check
from teleop_v2.contact_policy import HAND_FLOOR_POLICY, directional_practice_enabled, hand_floor_enabled
from teleop_v2.linear_grippers import HALF_STROKE_M, POLICY as GRIPPER_POLICY


@dataclass(frozen=True)
class MinimalConfiguration:
    """Same typed plant inputs; distinct authority identity and declared assurance."""
    base: BodyConfiguration
    latency_profile_name: str = 'local-v1'
    operator_translation_gain: float = 2.0
    model_manifest: tuple[Path, str] | None = None
    motion_policy="rhoda_joint_collision_live_swerve_v1"
    arm_control_policy="ik_position_v1"
    hand_floor_contact_policy=HAND_FLOOR_POLICY
    def __post_init__(self):
        if type(self.operator_translation_gain) not in (int,float) or self.operator_translation_gain not in (1,2):
            raise ValueError('explicit_operator_translation_gain_required')
    @property
    def controls(self):return self.base.controls
    @property
    def guard_backend(self):return "rhoda_native_sdk_v1"
    @property
    def files(self):return self.base.files
    @cached_property
    def identity(self):
        original=self.motion_policy+":"+self.hand_floor_contact_policy+":"+self.base.identity
        if self.latency_profile_name!='local-v1':original+=':'+self.latency_profile_name
        if self.operator_translation_gain!=2:original+=':translation-gain-1'
        if self.model_manifest is not None:original+=':'+self.model_manifest[1]
        return hashlib.sha256(original.encode()).hexdigest()
    def load(self):return self.base.load()
    def plant(self):
        arm,body,dynamics,park=self.load()
        manifest_path = None
        if self.model_manifest is not None:
            manifest_path, expected = self.model_manifest
            if hashlib.sha256(manifest_path.read_bytes()).hexdigest() != expected:
                raise ValueError('simulation model manifest changed')
        plant=BodyPlant(arm,body,self.base.initial_qpos,park,wheel_geometry_policy=POLICY,
            manifest_path=manifest_path,
            timing_policy=self.base.actuation_timing_policy,coupling_policy='measured_root_wheel_coupling_v1',
            drive_limits=dynamics.wheels,end_control_policy='unshaped_v1',
            reference_constraint_policy='joint_position_velocity_v1')
        if np.any(abs(plant.data.qpos[plant.body_qids[:17]]-park[:17])>body.tracking_error[:17]):
            raise ValueError('explicit_down_parked_startup_condition_required')
        from teleop_v2.model_compilation import release_startup_heap
        release_startup_heap()
        return plant

def _generated_body_profile_update(candidate, files):
    """Migrate the known locally generated profile pin without rewriting assets."""
    if len(files) != 3:
        return files
    path, digest = files[1]
    selected = candidate / 'profiles/body-motion-owner40-v070-prospective.json'
    previous = 'd1e6e37a7ecca2d86ae7ee80f3d2617efb39ff177686073062712756b9a8f7f1'
    current = 'c017e0ae10333a179dda017ddd9618b1a18a6ab96fda17d33269f47ceddec594'
    if (digest == previous and Path(path).resolve() == selected.resolve() and selected.is_file()
            and hashlib.sha256(selected.read_bytes()).hexdigest() == current):
        return files[:1] + ((path, current),) + files[2:]
    return files


def configuration(candidate,path=None,*,latency_profile_name="local-v1"):
    """Reuse the frozen selected numerical/model descriptors unchanged."""
    candidate=Path(candidate)
    default=Path(__file__).resolve().parent/"configuration.json"
    config_path=Path(path).resolve() if path is not None else default
    j=json.loads(config_path.read_text())
    manifest=j.pop('model_manifest',None)
    if manifest is not None:
        if not isinstance(manifest, list) or len(manifest) != 2:
            raise ValueError('expected generated model manifest name and SHA-256')
        name, sha = manifest
        if (not isinstance(name, str) or Path(name).name != name or not name
                or not isinstance(sha, str) or len(sha) != 64
                or any(c not in '0123456789abcdef' for c in sha)):
            raise ValueError('expected generated model manifest beside the configuration')
        manifest=(config_path.parent/name,sha)
    gain=j.pop('operator_translation_gain',2.0)
    j["files"]=tuple((str(Path(p)if Path(p).is_absolute()else candidate/"profiles"/Path(p).name),h) for p,h in j["files"])
    if manifest is not None:
        j["files"] = _generated_body_profile_update(candidate, j["files"])
    for key in ("initial_qpos","park_position","root_errors"): j[key]=tuple(j[key])
    j["controls"]=BodyInputPolicy(**j["controls"])
    from teleop_v2.latency_profile import latency_profile
    return MinimalConfiguration(BodyConfiguration(**j),latency_profile(latency_profile_name).name,gain,manifest)


class MinimalRuntime:
    """One caller owns plant and references. Workers can only propose arm targets.

    No BodyRuntime inheritance or geometry/qualification capability is implied.
    Existing browser bridges must select this explicit capability, not isinstance.
    """
    collision_recovery_policy='held_y_grab_simulation_v2'
    control_capabilities=frozenset(("body", "head", "actions", "cartesian_arms"))
    body_control_api="teleop-body-v1"
    reset_blocker_feedback=True
    qualified=False
    neck=None

    def __init__(self, cfg, *, robot_id="sim", source_clock_epoch="xr", workers=True,
                 latency_profile_name=None, interactive_preview=False):
        from teleop_v2.latency_profile import latency_profile
        selected=getattr(cfg,"latency_profile_name","local-v1")
        if latency_profile_name is not None and latency_profile_name!=selected:raise ValueError("latency_profile_configuration_mismatch")
        self.latency_profile=latency_profile(selected)
        self.configuration=cfg
        self.interactive_preview = interactive_preview
        self.restart_requested = False
        self._restart_release = None
        self._restart_hold = None
        self.profile,self.body_profile,self.dynamics,_=cfg.load()
        self.period_ns=round(self.body_profile.executor_period_s*1e9)
        prepare_native_execution()
        self.native=None
        self._pending_transaction=None
        self.plant=cfg.plant(); self.model=self.plant.model
        self.directional_collision = directional_practice_enabled(self.model)
        if self.directional_collision:
            self.collision_recovery_policy = None
        self.gripper_control=GRIPPER_POLICY if len(self.plant.gripper_actuators) else None
        self.practice_grasp = None
        prop_body = mujoco.mj_name2id(self.model.mj, mujoco.mjtObj.mjOBJ_BODY, 'handoff_baton')
        if prop_body >= 0:
            from handoff_practice import PracticeGrasp
            self.practice_grasp = PracticeGrasp(self.plant, prop_body)
        self.gripper_inputs=(None,None)
        self._enable_saved_ctrl=np.empty_like(self.plant.data.ctrl)
        self.registry=CaptureRegistry(); self.events=deque(maxlen=256)
        self.supervisor=Supervisor(robot_id=robot_id, config_hash=cfg.identity,
            model_hash=self.model.identity, source_clock_epoch=source_clock_epoch,
            plant_clock_epoch="local-monotonic", resolve_capture=self.registry.resolve,
            stationary_velocity=.002, require_enable=True,
            initial_alignment_policy=self.profile.raw.get("initial_alignment_policy"),
            candidate_admission_policy=self.profile.raw["candidate_admission_policy"],
            source_clock_rate_bound_ppm=self.profile.raw["source_clock_rate_bound_ppm"],
            execution_video_policy="current_display_after_admission_v1",
            presentation_policy="admitted_intent_witness_v1",latency_profile_name=self.latency_profile.name)
        self.supervisor.translation_gain=float(cfg.operator_translation_gain)
        self.target_validator=TargetValidator(source_clock_rate_bound_ppm=self.supervisor.source_clock_rate_bound_ppm,limits=TargetLimits(original_lifetime_ns=self.latency_profile.input_ns))
        self.checked_targets={}
        initial=self.plant._body_observation(self.plant.observe())
        self.body=TargetBodyReferences(JointState.create(initial.body.position),self.body_profile,enforce_brake_envelope=False,input_lifetime_ns=self.latency_profile.input_ns)
        wheel_limits=replace(self.dynamics.wheels,brake_policy="independent_axis_v1")
        self.wheels=TargetWheelReferences(JointState.create(initial.wheels.position),wheel_limits,enforce_brake_envelope=False,input_lifetime_ns=self.latency_profile.input_ns)
        self.guard=RhodaJointGuard(self.plant,self.dynamics,initial)
        self.operations=BodyOperations(self.supervisor,self.plant)
        self._park_health_origin=None
        self.head=BodyHead(self.supervisor,self.body_profile,lambda:self.last_observation.qpos[self.plant.body_qids[14:16]])
        self.body_inputs=BodyInputGate(cfg.controls,source_clock_epoch,latency_profile_name=self.latency_profile.name)
        self.base=BaseKinematics(self.model,self.body_profile,self.dynamics.wheels,stop_policy="rhoda_live_v1")
        self.actions=None; self.body_frame=None; self.body_continuity=((0,0),(0,0))
        self.last_observation=initial.original; self.observation_sequence=0
        self.sources={n:None for n in GROUPS}; self.arm_intents={n:None for n in ("left","right")}
        self.pending={}; self.submitted={}; self.workers={};self.arm_recovery=None
        self.budgets={n:0 for n in GROUPS}; self.wheel_budget=0;self.wheel_source=None
        self.last_applied_interval=None
        self.faults=[]; self.closed=False; self.serial=0; self.rest_start=None
        self.stats=dict(substeps=0, targets=0, ik_refusals=0, replacements=0)
        self.last_ik={}
        self.last_owner_start_ns=None
        self.supervisor.auxiliary_rest_check=self.at_rest
        self.supervisor.auxiliary_motion_mode=self._motion_mode
        self._observe(initial.original)
        self.collision_hold=None
        self.collision_recovery=False;self.recovery_y_edge=None;self.recovery_context=None;self.recovery_continuity=None;self.recovery_blocked_y_edge=None
        # Held-Y recovery needs a Y press observed after a release in the current
        # session/Stop/reset authority; a pre-Stop/pre-reset hold cannot re-enable.
        self._recovery_y_release_seen=None;self.recovery_y_fresh_press=None
        self.collision_monitor=None;self.collision_coverage=None;self.collision_submitted_revision=-1
        self.collision_sample=None;self.collision_checks=0
        self.collision_max_wall_gap_ns=0;self.collision_max_simulation_gap_s=0.
        try:
            self.collision=ModeledCollision(self.model,self.plant.body_qids,
                allow_hand_floor_contact=hand_floor_enabled(cfg))
            self.collision_result=self.collision.check(initial.original.qpos)
        except Exception as error:
            self.collision=None
            self.collision_result=CollisionResult(False,"collision_checker_unavailable:"+type(error).__name__,"startup")
        if not self.collision_result.accepted:self._collision_hold(self.collision_result,time.monotonic_ns())
        # Allocate once while disabled and before any control ingress exists.
        self.native=NativeExecution(self,initial_positions=np.r_[self.plant.data.qpos[self.plant.body_qids],self.plant.data.qpos[self.plant.wheel_qids]])
        try:
            if self.interactive_preview:
                self.native.driver.enable_preview_joint_stops()
            if self.directional_collision:
                if self.collision is None:
                    raise RuntimeError('practice_collision_geometry_unavailable')
                self.native.driver.configure_directional_collision(self.collision.first, self.collision.second)
            self.execution_artifact_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in execution_paths()}
            prepare_native_execution()  # Reject changes across startup capture.
            if workers:
                for side in ("left","right"):
                    self.workers[side]=LatestWorker(ik_target_factory,cfg,side,bool(self.gripper_control),name="minimal-ik-"+side)
                from arm_worker_recovery import ArmWorkerRecovery
                self.arm_recovery=ArmWorkerRecovery(self)
                inline_check = None
                if self.profile.raw.get('owner_collision_sampling') == 'inline_simulation_v1' and self.collision is not None:
                    inline_check = geometry_check(self.collision, self.model.identity, cfg.identity,
                        directional=self.directional_collision)
                self.collision_monitor = CollisionMonitor(cfg, self.model.identity, self.model.mj.nq,
                    inline_check=inline_check, directional=self.directional_collision)
        except BaseException as error:
            try:self.close()
            except BaseException as cleanup:
                raise BaseExceptionGroup('startup_and_cleanup_failed',[error,cleanup]) from error
            raise

    def dispatcher(self,select):
        if self.actions is not None: raise ValueError("one_owned_dispatcher")
        self.actions=ActionDispatcher(self.supervisor,select=select,head_handler=self.head.accept,
            body_handler=self.accept_body,body_fence_handler=self._body_health_loss,operation_handler=self.request_operation,y_state_handler=self._observe_recovery_y,grab_handler=self._begin_grab,
            final_transaction_handler=self._final_transaction,
            park_health_handler=(self._park_health_continuity if
                self.profile.raw.get("park_health_continuity_policy")=="captured_true_edges_original_200ms_v1" else None),
            park_presentation_handler=(self._park_presentation_frame if
                self.profile.raw.get("park_presentation_deadline_policy")=="local_capture_original_action_bound_v1" else None),
            physical_continuity_policy=self.profile.raw.get("physical_state_continuity_policy","strict_generation_v1"),
            state_witness_policy=self.profile.raw.get("operator_state_witness_policy"),
            ingress_policy=self.profile.raw.get("operator_ingress_policy"),
            handoff_witness_policy=self.profile.raw.get("operator_handoff_witness_policy"),
            enable_health_continuity_policy=self.profile.raw.get("enable_health_continuity_policy"),
            y_release_policy=self.profile.raw.get("y_release_policy"),
            y_hold_policy=self.profile.raw.get("y_hold_policy"))
        return self.actions

    def _body_health_loss(self,channel,now_ns,*,arming_only=False):
        # Expired TRUE handoffs can restore the same edge in this batch; the
        # existing finite modes must observe the intervening loss immediately.
        self.body_inputs.withdraw(channel)
        if arming_only:return
        if self.collision_recovery:self._end_collision_recovery(now_ns)
        if self.operations.parking:
            self.operations.abort('park_authority_or_health_lost',now_ns)
            self.body.brake();self.wheels.brake()

    def _continuity(self):
        return tuple(self.actions._cursors[n].edge_generation if self.actions and n in self.actions._cursors else 0
            for n in ("focus:global","tracking:left","tracking:right"))

    def _body_context(self): return (*self.operations.context(),self.operations.generation)

    def _motion_mode(self):
        modes=[self.body.mode(n) for n in GROUPS]+[self.wheels.reference.mode]
        return "braking" if "braking" in modes else "pursuit" if "pursuit" in modes else "hold"

    @property
    def status_label(self):
        if self.faults:return "Fault"
        if self.supervisor.stop_latched:return self.supervisor.status_label
        if self.collision_hold:return "Holding"
        if self.operations.parking:return "Parking"
        if self.operations.phase=="parked_disabled":return "Parked"
        return self.supervisor.status_label

    def at_rest(self,now_ns):
        o=self.last_observation
        return bool(0<=now_ns-o.sample_ns<250_000_000 and self.rest_start is not None and
            now_ns-self.rest_start[0]>=100_000_000 and o.simulation_time_s-self.rest_start[1]>=.1-1e-10 and
            self.body.at_rest and self.wheels.at_rest and self.plant._at_rest())

    def _observe(self,o,processed_now=None):
        self.last_observation=o; self.observation_sequence+=1
        source=SourceTime("local-monotonic",o.sample_ns,o.sample_ns,o.sample_ns+1_000_000_000)
        for side in ("left","right"):
            ix=INDICES[side]
            self.supervisor.observe(Observation(side,self.observation_sequence,(source,)*3,
                tuple(o.arm_position[ix]),tuple(o.arm_velocity[ix]),tuple(o.arm_effort[ix])),o.sample_ns if processed_now is None else processed_now)
            if np.any(abs(o.arm_acceleration[ix])>.2):
                self.supervisor.invalidate_stationary(side,self.observation_sequence,o.sample_ns if processed_now is None else processed_now,reason="measured_acceleration")
            elif self.body.mode(side)=="hold":
                self.supervisor.mark_rest(side,self.observation_sequence,o.sample_ns if processed_now is None else processed_now,braking_reference_complete=True)
        quiet=self.body.at_rest and self.wheels.at_rest and self.plant._at_rest()
        if not quiet:self.rest_start=None
        elif self.rest_start is None:self.rest_start=(o.sample_ns,o.simulation_time_s)

    def _collision_check(self,reference=None):
        if self.collision is None:
            return CollisionResult(False,"collision_checker_unavailable","measured")
        try:
            result=self.collision.check(self.last_observation.qpos,reference)
            if (type(result)is not CollisionResult or type(result.accepted)is not bool or
                    (result.accepted and (result.reason!="clear" or result.snapshot not in ("measured","next_reference")))):
                raise ValueError("typed_collision_result_required")
            return result
        except Exception as error:
            return CollisionResult(False,"collision_checker_invalid:"+type(error).__name__,"measured")

    def _collision_hold(self,result,now_ns):
        # Coupled pairs conservatively fence every motion axis. Numerical
        # braking continues even when the checker remains failed/unavailable.
        self.body.brake();self.wheels.brake();self.pending.clear()
        if self.collision_recovery:self.recovery_blocked_y_edge=self.recovery_y_edge
        self.collision_recovery=False;self.recovery_y_edge=None;self.recovery_context=None;self.recovery_continuity=None
        if self.collision_hold is not None:return
        self.collision_hold=result
        self.head.withdraw();self.body_inputs.withdraw();self.base.withdraw()
        s=self.supervisor
        s.disable_operation(s.owner,s.session_epoch,now_ns)
        self.operations.abort(result.reason,now_ns)
        self.operations.phase="supported_hold" if self.plant.support_enabled else "disabled"
        self.operations.reason=result.reason
        self.events.append(dict(kind="collision_hold",now_ns=now_ns,reason=result.reason,
            snapshot=result.snapshot,pair=result.pair,margin_m=result.margin_m))

    def _poll_collision(self, *, submit=False):
        monitor=self.collision_monitor
        if monitor is None:return
        o=self.last_observation;now=time.monotonic_ns()
        if getattr(monitor,'inline',False):
            latest=monitor.last_submitted
            if submit or latest is None or now-latest[1]>=20_000_000:
                # Independently acquire the owner-held simulation state. A
                # paused MuJoCo can be sampled at the same physics revision.
                qpos=self.plant.data.qpos.copy()
                monitor.submit(qpos, sample_ns=now, revision=self.plant.revision,
                    simulation_s=float(self.plant.data.time), now_ns=time.monotonic_ns())
        elif submit and o.revision!=self.collision_submitted_revision:
            monitor.submit(o.qpos,sample_ns=o.sample_ns,revision=o.revision,
                simulation_s=o.simulation_time_s,now_ns=now)
            self.collision_submitted_revision=o.revision
        coverage=monitor.poll(lookahead_ns=2_000_000)
        self.collision_coverage=coverage
        evidence=monitor.evidence()
        self.collision_result=coverage.result or CollisionResult(False,coverage.reason,'measured')
        self.collision_sample=dict(checked_ns=time.monotonic_ns(),
            revision=coverage.revision,sample_ns=coverage.sample_ns,simulation_s=coverage.simulation_s,
            reference=None,result=self.collision_result,coverage=coverage,monitor=evidence)
        self.collision_checks=monitor.accepted
        if coverage.hold and not coverage.awaiting_new_epoch and self.supervisor.operator_enabled and not self.collision_recovery:
            self._collision_hold(CollisionResult(False,coverage.reason,'measured'),time.monotonic_ns())

    def _snapshot_collision(self):
        if self.collision_monitor is not None:
            self._poll_collision();return
        checked_ns=time.monotonic_ns();previous=self.collision_sample
        self.collision_result=self._collision_check()
        self.collision_sample=dict(checked_ns=checked_ns,revision=self.last_observation.revision,
            sample_ns=self.last_observation.sample_ns,simulation_s=self.last_observation.simulation_time_s,
            reference=None,result=self.collision_result)
        self.collision_checks+=1
        if previous is not None:
            self.collision_max_wall_gap_ns=max(self.collision_max_wall_gap_ns,checked_ns-previous['checked_ns'])
            self.collision_max_simulation_gap_s=max(self.collision_max_simulation_gap_s,
                self.last_observation.simulation_time_s-previous['simulation_s'])

    def _recovery_context(self):
        s=self.supervisor
        return (s.owner,s.session_epoch,s.source_clock_epoch,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision)

    def _recovery_state_source(self,key,now_ns):
        if (not self.collision_recovery or self.actions is None or self.recovery_context!=self._recovery_context() or
                self.recovery_continuity!=self._continuity()):return None
        cursor=self.actions._leases.get(key)
        if cursor is None or not cursor.pressed:return None
        if key=='y:global' and (cursor.edge_generation,cursor.edge_source_ns)!=self.recovery_y_edge:return None
        stamp=cursor.stamp;s=self.supervisor
        # Enable/calibration may revise alignment while the same physical Y
        # hold remains acquired. No session/Stop/config/model/scene may change.
        if ((stamp.session_epoch,cursor.source.clock_epoch,stamp.stop_generation,stamp.config_hash,stamp.model_hash,stamp.scene_revision)!=
                (s.session_epoch,s.source_clock_epoch,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision) or
                not cursor.source.valid(now_ns,s.source_clock_epoch) or cursor.source.upper_age(now_ns)>=200_000_000):return None
        return cursor.source

    def _recovery_y_source(self,now_ns):return self._recovery_state_source('y:global',now_ns)

    def _recovery_y_authority(self):
        # Grip rises acquire an arm; other existing input-loss revisions fence Y.
        s=self.supervisor
        return (*self._recovery_context(),s._reset_serial,s.input_loss_revision-s._input_grip_rises)

    def _observe_recovery_y(self,action,source,now_ns):
        if self.interactive_preview and (self.faults or self.collision_hold is not None):
            self._observe_restart_y(action, source, now_ns)
            return True
        if self.directional_collision:
            return False
        authority=self._recovery_y_authority()
        if not action.pressed:self._recovery_y_release_seen=(authority,action.edge_generation)
        elif self._recovery_y_release_seen==(authority,action.edge_generation-1):
            self.recovery_y_fresh_press=(authority,(action.edge_generation,action.edge_source_ns))
        if self.collision_recovery:
            # Validate the PREVIOUS accepted lease before renewal/release.
            if not action.pressed:
                self._end_collision_recovery(now_ns,clear_release=self._recovery_valid(now_ns))
            elif ((action.edge_generation,action.edge_source_ns)!=self.recovery_y_edge or
                    self._recovery_y_source(now_ns) is None):
                self._end_collision_recovery(now_ns)
        # Record the physical modifier even with grips pressed. This alone
        # grants no Enable, calibration, acquisition or movement.
        return bool(action.pressed and self.plant.support_enabled and
            (self.collision_recovery or (self.collision_hold is not None and not self._collision_check().accepted) or
                not self.supervisor.operator_enabled and any(c.grip_pressed for c in self.supervisor.channels.values())))

    def _observe_restart_y(self, action, source, now_ns):
        """A fresh 3-second hold requests a new disabled simulation owner."""
        if not action.pressed:
            self._restart_release = action.edge_generation
            self._restart_hold = None
            return
        prior = self.actions._leases.get('y:global')
        if (prior is None or not self.actions._fresh_state('y:global', prior.pressed, now_ns)
                or not self.actions._fresh_state('focus:global', True, now_ns)
                or not self.actions._fresh_state('tracking:left', True, now_ns)
                or not self.actions._fresh_state('b:global', False, now_ns)):
            self._restart_release = self._restart_hold = None
            return
        edge = (action.edge_generation, action.edge_source_ns)
        if (not prior.pressed and self._restart_release == prior.edge_generation
                and action.edge_generation == prior.edge_generation + 1
                and action.edge_source_ns > prior.edge_source_ns):
            self._restart_hold = (edge, source.latest_ns)
        elif (prior.pressed and edge == (prior.edge_generation, prior.edge_source_ns)
                and self._restart_hold is not None and self._restart_hold[0] == edge):
            if source.earliest_ns - self._restart_hold[1] >= 3_000_000_000:
                self.restart_requested = True
        else:
            self._restart_hold = None
        self._restart_release = None

    def _record_prepare_failure(self,error,where):
        self.operations.reason='native_setup_failed'
        self.events.append(dict(kind='native_setup_failed',where=where,error=repr(error),
            support_enabled=self.plant.support_enabled,operator_enabled=self.supervisor.operator_enabled,
            retained_native_context_present=bool(self.native is not None and getattr(self.native.driver,'ctx',None)),
            cleanup='no_context' if type(error)is RuntimeError and str(error)=='unsupported_model' else 'not_established'))

    def _begin_grab(self,action,source,evidence,action_id,now_ns):
        """Only called after authenticated current direct geometry qualification."""
        s=self.supervisor
        def acquire():
            return s.begin_grab(action.channel,action_id,action.participant_id,action.stamp,
                evidence.anchor,evidence.observation_sequence,now_ns,geometry_qualified=True)
        if self.directional_collision:
            return acquire(),False
        if self.collision_recovery:
            return (acquire(),True) if self._recovery_valid(now_ns) else (None,False)
        y=self.actions._leases.get('y:global')
        edge=None if y is None else (y.edge_generation,y.edge_source_ns)
        if y is None or not y.pressed:return acquire(),False
        if type(action.selection)is not DirectSelectionWitness:return None,False
        # One explicit original physical Y hold; a lost recovery gesture cannot
        # be resurrected by a later TRUE sample or another grip.
        if (edge==self.recovery_blocked_y_edge or self.faults or
                self.recovery_y_fresh_press!=(self._recovery_y_authority(),edge) or
                not self.plant.support_enabled or self.operations.parking or
                not self.actions._fresh_state('y:global',True,now_ns) or
                not self.actions._operation_eligible(now_ns)):
            return None,False
        c=s.channels[action.channel]
        if c.grabbed or c.release_required or not c.acquire_edge or not c.grip_pressed:return None,False
        chosen=self.native
        def fresh():
            checked=time.monotonic_ns();current=self.actions._leases.get('y:global')
            grip=self.actions._leases.get('grip:'+action.channel)
            return bool(current is y and current.pressed and
                (current.edge_generation,current.edge_source_ns)==edge and
                source.valid(checked,s.source_clock_epoch) and source.upper_age(checked)<INPUT_LIFETIME_NS and
                grip is not None and grip.source.valid(checked,s.source_clock_epoch) and grip.source.upper_age(checked)<INPUT_LIFETIME_NS and
                self.actions._fresh_state('y:global',True,checked) and
                self.actions._fresh_state('grip:'+action.channel,True,checked) and
                self.actions._operation_eligible(checked) and
                action.stamp==s.stamp(action.channel) and
                c.observation is not None and c.observation.sequence==evidence.observation_sequence and
                not self.faults and self.plant.support_enabled and not self.operations.parking)
        if chosen is None or not fresh():return None,False
        if chosen.stop_generation!=s.stop_generation:
            try:rearmed=chosen.rearm_at_rest()
            except BaseException as error:
                self._rollback_native_rearm()
                if not isinstance(error,Exception):raise
                self._record_prepare_failure(error,'held_y_rearm');return None,False
            if not rearmed:
                self._record_prepare_failure(RuntimeError('native_rearm_rejected'),'held_y_rearm');return None,False
            if not fresh():self._rollback_native_rearm();return None,False
        try:
            recovered=chosen.driver.recover_collision(min(y.source.earliest_ns+200_000_000,y.source.proof_expires_ns))
        except BaseException as error:
            self._rollback_native_rearm()
            if not isinstance(error,Exception):raise
            self._record_prepare_failure(error,'held_y_recover');return None,False
        if not recovered or not fresh():self._rollback_native_rearm();return None,False
        # Snapshot the precise supervisor fields this acquisition mutates;
        # rollback does not depend on fallible disable/brake bookkeeping.
        prior=(s.operator_enabled,s.calibrated,s._actions.copy(),c.__dict__.copy(),
               s._gesture_start,s._gesture_generation,s._reset_health_until_ns,s.pending_reset)
        prior_hold=self.collision_hold
        prior_identity=self._recovery_context()
        prior_operation=(self.operations.phase,self.operations.reason,self.operations.generation,
                         self.operations.operation,self.operations._rest_since,self.operations._last_revision,self.operations._rest_simulation)
        prior_recovery=(self.recovery_y_edge,self.recovery_context,self.recovery_continuity,self.recovery_blocked_y_edge)
        original_leases={key:self.actions._leases.get(key) for key in
            ('y:global','grip:'+action.channel,'focus:global','tracking:left','tracking:right')}
        def revoke():
            restored=self._recovery_context()==prior_identity and self._rollback_native_rearm()
            if restored:
                s.operator_enabled,s.calibrated=prior[:2]
                s._actions=prior[2];c.__dict__.clear();c.__dict__.update(prior[3])
                s._gesture_start,s._gesture_generation,s._reset_health_until_ns,s.pending_reset=prior[4:]
            else:
                chosen.commit_rearm()
                s.operator_enabled=s.calibrated=False
                for ch in s.channels.values():
                    ch.generation+=1;ch.grabbed=ch.acquire_edge=False;ch.latest=ch.anchor=None
            self.collision_hold=prior_hold;self.collision_recovery=False
            (self.operations.phase,self.operations.reason,self.operations.generation,self.operations.operation,
             self.operations._rest_since,self.operations._last_revision,self.operations._rest_simulation)=prior_operation
            (self.recovery_y_edge,self.recovery_context,self.recovery_continuity,self.recovery_blocked_y_edge)=prior_recovery
        def post_grab_fresh(original,frame):
            checked=time.monotonic_ns()
            return bool(original is source and self._recovery_context()==prior_identity and not s.stop_latched and
                s.operator_enabled and s.calibrated and c.grabbed and c.observation is not None and
                c.observation.sequence==evidence.observation_sequence and source.valid(checked,s.source_clock_epoch) and
                source.upper_age(checked)<INPUT_LIFETIME_NS and frame is not None and
                frame.reference==evidence.reference and s._video_reason(frame,checked) is None and
                s.healthy and s.focused and s.clock_valid and
                all(cursor is not None and self.actions._leases.get(key) is cursor and cursor.pressed and
                    cursor.source.valid(checked,s.source_clock_epoch) and cursor.source.upper_age(checked)<INPUT_LIFETIME_NS
                    for key,cursor in original_leases.items()) and
                not any(s._feedback_reason(name,checked) for name in s.channels))
        rollback_started=False
        try:
            if not s.enable_collision_recovery(s.owner,s.session_epoch,now_ns,
                    support_enabled=self.plant.support_enabled):
                rollback_started=True;revoke();return None,False
            ack=acquire()
            if ack is None:
                rollback_started=True;revoke();return None,False
            self.collision_hold=None;self.collision_recovery=True
            self.pending.clear();self.submitted.clear()
            self.recovery_y_edge=edge;self.recovery_context=self._recovery_context()
            self.recovery_continuity=self._continuity()
            self.operations.phase='enabled';self.operations.reason='collision_recovery_held_y'
            if not prior[0]:self.operations.generation+=1
            self.operations.operation=None;self.operations._clear_rest()
            self.actions.y_gesture.cancel()
            self.events.append(dict(kind='collision_recovery_enter',now_ns=now_ns,edge=edge,
                source=y.source,continuity=self.recovery_continuity,physics_revision=self.last_observation.revision,
                entry='direct_grab',channel=action.channel))
            self._pending_transaction=('recovery_grab_acknowledged',post_grab_fresh,revoke)
            return ack,True
        except BaseException as error:
            if rollback_started:raise
            try:revoke()
            except BaseException as cleanup:
                raise BaseExceptionGroup('held_y_commit_and_rollback_failed',[error,cleanup]) from error
            if not isinstance(error,Exception):raise
            self._record_prepare_failure(error,'held_y_commit');return None,False

    def _recovery_valid(self,now_ns):
        s=self.supervisor
        return bool(not self.faults and s.connected and s.operator_enabled and not s.stop_latched and
            s.healthy and s.focused and s.clock_valid and all(c.tracked for c in s.channels.values()) and
            all(self._recovery_state_source(key,now_ns) is not None for key in
                ('y:global','focus:global','tracking:left','tracking:right')) and
            not any(s._feedback_reason(side,now_ns) for side in s.channels) and
            s._video_reason(s.presentation,now_ns) is None)

    def _collision_deadline(self,coverage,now_ns):
        if self.collision_recovery:
            source=self._recovery_y_source(now_ns)
            return min(source.earliest_ns+200_000_000,source.proof_expires_ns) if source is not None else 0
        return (coverage.coverage_deadline_ns if coverage is not None and not coverage.hold else
            (2**63-1 if coverage is not None and coverage.awaiting_new_epoch else 0))

    def _recovery_blocker(self,now_ns):
        """Failure-only diagnostic; no extra admission work on healthy cycles."""
        s=self.supervisor
        for name,ok in (('plant_fault',not self.faults),('connected',s.connected),
                ('enabled',s.operator_enabled),('stop',not s.stop_latched),('healthy',s.healthy),
                ('focus',s.focused),('clock',s.clock_valid),
                ('context',self.recovery_context==self._recovery_context()),
                ('continuity',self.recovery_continuity==self._continuity())):
            if not ok:return name
        for key in ('y:global','focus:global','tracking:left','tracking:right'):
            if self._recovery_state_source(key,now_ns) is None:return 'original_lease:'+key
        for side in s.channels:
            if not s.channels[side].tracked:return 'tracking:'+side
            reason=s._feedback_reason(side,now_ns)
            if reason:return reason+':'+side
        return s._video_reason(s.presentation,now_ns) or 'explicit_y_release'

    def _end_collision_recovery(self,now_ns,*,clear_release=False):
        edge=self.recovery_y_edge
        clear=False
        if clear_release:
            result=self._collision_check()
            clear=result.accepted
            if clear and self.collision_monitor is not None:
                clear=self.collision_monitor.rearm_after_recovery_release()
                if clear:self.collision_coverage=self.collision_monitor.coverage()
        self.events.append(dict(kind='collision_recovery_end',now_ns=now_ns,
            reason='clear_release' if clear else 'held_y_or_authority_lost',
            blocker='clear_release' if clear else self._recovery_blocker(now_ns),edge=edge,
            physics_revision=self.last_observation.revision))
        self.recovery_blocked_y_edge=edge
        self.pending.clear();self.submitted.clear()
        self.collision_recovery=False;self.recovery_y_edge=None;self.recovery_context=None;self.recovery_continuity=None
        if clear:
            self.collision_hold=None;self.operations.reason='collision_recovery_clear_release'
            return
        self.collision_hold=None
        self._collision_hold(CollisionResult(False,'collision_recovery_ended','measured'),now_ns)

    def _final_transaction(self,kind,source,frame,commit=True):
        pending=self._pending_transaction;self._pending_transaction=None
        if pending is None:return bool(kind=='recovery_grab_acknowledged' and self.collision_recovery)
        expected,valid,rollback=pending
        try:
            accepted=kind==expected and commit and valid(source,frame)
        except BaseException as error:
            try:rollback()
            except BaseException as cleanup:
                raise BaseExceptionGroup('final_validation_and_rollback_failed',[error,cleanup]) from error
            raise
        if not accepted:
            rollback()
            return False
        try:
            if self.native is not None:self.native.commit_rearm()
        except BaseException as error:
            try:rollback()
            except BaseException as cleanup:
                raise BaseExceptionGroup('commit_and_rollback_failed',[error,cleanup]) from error
            raise
        return True

    def _rollback_native_rearm(self):
        restored=self.native is None or self.native.rollback_rearm()
        if not restored:
            self.supervisor.operator_enabled=self.supervisor.calibrated=False
            self.faults.append(dict(reason='native_rearm_rollback_unavailable'))
            self.body.brake();self.wheels.brake()
        return restored

    def request_operation(self,request,now_ns):
        self._pending_transaction=None
        if self.collision_recovery or request.kind=='enable' and self.faults:return False
        self.collision_result=self._collision_check()
        if not self.collision_result.accepted:
            self._collision_hold(self.collision_result,now_ns);return False
        if request.kind=="enable" and self.collision_monitor is not None:
            self._poll_collision();c=self.collision_coverage
            if (not self.collision_monitor.ready or c.result is None or not c.result.accepted or
                    time.monotonic_ns()+2_000_000>=c.coverage_deadline_ns):return False
        eligible=bool(self.actions and self.actions._operation_eligible(now_ns))
        if request.kind=="disable":
            try:
                clearance=self.collision.park_floor_height(self.last_observation.qpos,self.plant.park_position)
            except (ValueError,RuntimeError):
                self.operations.reason="park_floor_height_unavailable"
                return False
            self.park_height_admission=clearance
            if not clearance["accepted"]:
                self.operations.reason=clearance["reason"]
                self.events.append(dict(kind="park_rejected",now_ns=now_ns,**clearance))
                return False
        if request.kind=="disable" and not self.collision.check_park_hand_floor(self.last_observation.qpos).accepted:
            self.operations.reason="park_hand_surface_contact"
            return False
        health=({n:self.actions._leases.get(n) for n in ("focus:global","tracking:left","tracking:right")}
            if request.kind=="disable" and self.actions is not None and
                self.profile.raw.get("park_health_continuity_policy")=="captured_true_edges_original_200ms_v1" else None)
        def current_enable_fresh():
            checked=time.monotonic_ns();y=self.actions.y_gesture.last
            source=None if y is None else y['source']
            return bool(source is not None and source.original==request.source_original_ns and
                source.valid(checked,self.supervisor.source_clock_epoch) and source.upper_age(checked)<self.latency_profile.input_ns and
                request.context==self.operations.context() and self.actions._operation_eligible(checked) and self.at_rest(checked) and
                all(self.actions._fresh_state(stream,pressed,checked) for stream,pressed in (
                    ('neutral:global',True),('grip:left',False),('grip:right',False))))
        prior_supported=self.plant.support_enabled
        prior_hold_state=None
        if request.kind=='enable' and prior_supported:
            np.copyto(self._enable_saved_ctrl,self.plant.data.ctrl)
            prior_hold_state=(self.body,self.wheels,self.sources,self.arm_intents,self.wheel_source,
                self.plant._body_hold,self.plant._interval_reference,self.plant._interval_wheels,self._enable_saved_ctrl)
        if request.kind=='enable' and eligible and self.supervisor.enable_ready(now_ns):
            try:
                if self.native is None or not self.native.rearm_at_rest():
                    self._record_prepare_failure(RuntimeError('native_rearm_rejected'),'enable');return False
            except BaseException as error:
                self._rollback_native_rearm()
                if not isinstance(error,Exception):raise
                self._record_prepare_failure(error,'enable');return False
            if not current_enable_fresh():
                self._rollback_native_rearm()
                self.events.append(dict(kind='native_prepare_expired',where='enable',now_ns=time.monotonic_ns()))
                return False
        # The existing supervisor API mutates flags and channel generations
        # before its event/brake bookkeeping can fail. Retain an exact scoped
        # pre-grant snapshot so that a failed commit does not need disable().
        supervisor=self.supervisor
        fields=('operator_enabled','calibrated','calibration_revision','coupled_revision',
                '_submitted_candidate','_initial_alignment_reservation','_gesture_start',
                '_gesture_generation','_reset_health_until_ns','pending_reset')
        prior_collision_hold=self.collision_hold
        prior_fields={name:getattr(supervisor,name) for name in fields} if request.kind=='enable' else None
        prior_channels={name:channel.__dict__.copy() for name,channel in supervisor.channels.items()} if prior_fields is not None else None
        prior_actions=supervisor._actions.copy() if prior_fields is not None else None
        prior_identity=(supervisor.owner,supervisor.session_epoch,supervisor.stop_generation,
                        supervisor.config_hash,supervisor.model_hash,supervisor.scene_revision)
        witnessed={name:self.actions._leases.get(name) for name in
                   ('focus:global','tracking:left','tracking:right','neutral:global','grip:left','grip:right')} if prior_fields is not None else None
        def rollback_enable():
            current_identity=(supervisor.owner,supervisor.session_epoch,supervisor.stop_generation,
                              supervisor.config_hash,supervisor.model_hash,supervisor.scene_revision)
            if current_identity==prior_identity:
                restored=True
                if prior_supported or not self.plant.support_enabled:restored=self._rollback_native_rearm()
                elif self.native is not None:self.native.commit_rearm()
                if restored and prior_hold_state is not None:
                    (self.body,self.wheels,self.sources,self.arm_intents,self.wheel_source,
                     self.plant._body_hold,self.plant._interval_reference,self.plant._interval_wheels,ctrl)=prior_hold_state
                    self.plant.data.ctrl[:]=ctrl
                if restored:
                    for name,value in prior_fields.items():setattr(supervisor,name,value)
                    for name,values in prior_channels.items():
                        supervisor.channels[name].__dict__.clear();supervisor.channels[name].__dict__.update(values)
                    supervisor._actions=prior_actions
                else:
                    supervisor.operator_enabled=supervisor.calibrated=False
                    for channel in supervisor.channels.values():
                        channel.generation+=1;channel.grabbed=channel.acquire_edge=False;channel.latest=channel.anchor=None
            else:
                if self.native is not None:self.native.commit_rearm()
                supervisor.operator_enabled=supervisor.calibrated=False
                for channel in supervisor.channels.values():
                    channel.generation+=1;channel.grabbed=channel.acquire_edge=False;channel.latest=channel.anchor=None
            self.operations.phase='supported_hold' if self.plant.support_enabled else 'disabled'
            self.operations.reason='enable_transaction_rejected'
            self.collision_hold=prior_collision_hold
        def still_fresh_after_enable():
            checked=time.monotonic_ns();y=self.actions.y_gesture.last
            source=None if y is None else y['source']
            identity=(supervisor.owner,supervisor.session_epoch,supervisor.stop_generation,
                      supervisor.config_hash,supervisor.model_hash,supervisor.scene_revision)
            return bool(identity==prior_identity and not supervisor.stop_latched and source is not None and
                source.original==request.source_original_ns and source.valid(checked,supervisor.source_clock_epoch) and
                source.upper_age(checked)<self.latency_profile.input_ns and supervisor.healthy and supervisor.focused and supervisor.clock_valid and
                all(cursor is not None and self.actions._leases.get(name) is cursor and
                    cursor.source.valid(checked,supervisor.source_clock_epoch) and
                    cursor.source.upper_age(checked)<self.latency_profile.input_ns for name,cursor in witnessed.items()) and
                not any(supervisor._feedback_reason(name,checked) for name in supervisor.channels) and
                supervisor._video_reason(supervisor.presentation,checked) is None)
        try:
            accepted=self.operations.request(request,now_ns,eligible=eligible,continuity=self._continuity(),
                    post_support_check=current_enable_fresh if request.kind=='enable' else None)
        except BaseException as error:
            if prior_fields is not None:
                rollback_enable();self._record_prepare_failure(error,'enable_commit')
            if not isinstance(error,Exception):raise
            return False
        if not accepted:
            if prior_fields is not None:rollback_enable()
            return False
        if request.kind=='enable' and not still_fresh_after_enable():
            rollback_enable()
            self.events.append(dict(kind='native_commit_expired',where='enable',now_ns=time.monotonic_ns()))
            return False
        self._park_health_origin=None
        if health is not None:
            captured={}
            for stream,lease in health.items():
                if lease is None:continue
                channel=stream.split(":")[1]
                current=(self.supervisor.stamp(channel) if channel in self.supervisor.channels else
                    replace(self.supervisor.stamp("left"),grab_generation=0))
                captured[stream]=(lease.stamp,current,lease.edge_generation,lease.edge_source_ns)
            self._park_health_origin=(self.operations.operation,captured)
        try:
            self.head.withdraw();self.body_inputs.withdraw();self.base.withdraw();self.pending.clear();self.submitted.clear()
            if request.kind=="enable":
                self.collision_hold=None
                body,wheels=self.operations.hold_origin
                self.body=TargetBodyReferences(body,self.body_profile,enforce_brake_envelope=False,input_lifetime_ns=self.latency_profile.input_ns)
                wheel_limits=replace(self.dynamics.wheels,brake_policy="independent_axis_v1")
                self.wheels=TargetWheelReferences(wheels,wheel_limits,enforce_brake_envelope=False,input_lifetime_ns=self.latency_profile.input_ns)
                self.sources={n:None for n in GROUPS};self.arm_intents={n:None for n in ("left","right")}
                self.wheel_source=None
                if self.collision_monitor is not None:
                    if not self.collision_monitor.rearm_after_enable():
                        rollback_enable()  # Revoke provisional authority before fallible Hold bookkeeping.
                        failed_ns=time.monotonic_ns()
                        self._collision_hold(CollisionResult(False,'collision_enable_coverage_lost','measured'),failed_ns)
                        self.operations.reason='collision_enable_coverage_lost'
                        self.events.append(dict(kind='operation_rejected',operation='enable',reason='collision_enable_coverage_lost',now_ns=failed_ns))
                        return False
                    self.collision_coverage=self.collision_monitor.coverage()
            else:self.body.brake();self.wheels.brake()
            self.events.append(dict(kind="operation",operation=request.kind,now_ns=now_ns))
            if request.kind=='enable':self._pending_transaction=('enable_acknowledged',lambda source,frame:still_fresh_after_enable(),rollback_enable)
            return True
        except BaseException as error:
            if prior_fields is not None:
                rollback_enable();self._record_prepare_failure(error,'enable_finalize')
            if not isinstance(error,Exception):raise
            return False

    def accept_body(self,action,source,frame,now_ns,ready,continuity):
        accepted=self.body_inputs.update(action.body_controls,source,action.sequence,now_ns,
            context=self._body_context(),base_ready=ready[0],torso_ready=ready[1],continuity=continuity)
        if accepted:
            self.body_frame=frame; self.body_continuity=continuity
            self.supervisor.admit_presented_witness(frame,self.supervisor.owner,self.supervisor.session_epoch,now_ns)
            if self.gripper_control:
                triggers=action.body_controls.triggers or (None,None)
                context=self._body_context()
                self.gripper_inputs=tuple((value,source,frame,context,token) if value is not None and tracked else None
                                          for value,tracked,token in zip(triggers,ready,continuity))
        return accepted

    def _update_grippers(self, now):
        if not self.gripper_control:
            return
        supervisor=self.supervisor
        usable=self._global_common(now) and not self.operations.parking and not self.collision_recovery
        context=self._body_context()
        focus,left,right=self._continuity()
        fresh_targets=[]
        for index,side in enumerate(('left','right')):
            intent=self.gripper_inputs[index]
            target,deadline=0.0,0
            if usable and intent is not None:
                closure,source,frame,authority,token=intent
                if (authority==context and token==(focus,(left,right)[index])
                        and source.valid(now,supervisor.source_clock_epoch)
                        and supervisor._video_reason(frame,now) is None
                        and supervisor._feedback_reason(side,now) is None
                        and self.actions is not None
                        and all(self.actions._fresh_state(key,True,now) for key in ('focus:global','tracking:'+side))):
                    capture=supervisor.resolve_capture(frame.reference)
                    lease_sources=[source,*(self.actions._leases[key].source
                                   for key in ('focus:global','tracking:'+side))]
                    observation=supervisor.channels[side].observation
                    deadline=min(frame.valid_until_ns,capture.proof_expires_ns,
                        capture.earliest_ns+self.latency_profile.video_ns,
                        *(min(t.proof_expires_ns,t.earliest_ns+self.latency_profile.input_ns) for t in lease_sources),
                        *(min(t.proof_expires_ns,t.earliest_ns+250_000_000) for t in observation.field_times))
                    target=HALF_STROKE_M*(1.0-closure)
            self.native.driver.set_gripper_target(index,target,deadline)
            fresh_targets.append(target if now < deadline else None)
        if self.practice_grasp is not None:
            self.practice_grasp.update(fresh_targets)

    def _global_common(self,now):
        s=self.supervisor
        return bool(not self.faults and self.collision_hold is None and
            (self._recovery_valid(now) if self.collision_recovery else
                self.collision_monitor is None or self.collision_coverage is not None and not self.collision_coverage.hold) and s.connected and s.operator_enabled and s.calibrated and
            not s.stop_latched and s.healthy and s.focused and s.clock_valid and
            0<=now-self.last_observation.sample_ns<=250_000_000)

    def _common(self,now):
        # Shared body/lifecycle work retains both arm-feedback gates. Arm
        # admission/fencing checks each original channel independently.
        return self._global_common(now) and all(self.supervisor._feedback_reason(n,now)is None for n in self.supervisor.channels)

    def _fresh_body(self,now):
        common=self._common(now) and self.body_frame is not None and self.supervisor._execution_video_reason(self.body_frame,now) is None
        ready=tuple(bool(common and self.actions and self.actions._fresh_state("tracking:"+n,True,now)
            and self.actions._fresh_state("focus:global",True,now)) for n in ("left","right"))
        c=self._continuity(); tokens=((c[0],c[1]),(c[0],c[2]))
        return self.body_inputs.sample(now,context=self._body_context(),base_ready=ready[0],torso_ready=ready[1],continuity=tokens)

    def _replace(self,name,target,source,now,velocity=False,max_velocity=None):
        self.body.replace(name,target,source.earliest_ns+self.latency_profile.input_ns,now,velocity=velocity,max_velocity=max_velocity)
        self.sources[name]=source; self.budgets[name]=source.earliest_ns+self.latency_profile.input_ns-now; self.stats["replacements"]+=1

    def _reject_target(self,side,intent,reason,now):
        self.pending.pop(side,None);self.body.brake(side)
        self.submitted[side]=intent.sequence
        self.last_ik[side]=dict(sequence=intent.sequence,observed_ns=now,accepted=False,reason=reason)
        self.events.append(dict(kind='target_rejection',side=side,reason=reason,now_ns=now,
            physics_revision=self.last_observation.revision,sample_ns=self.last_observation.sample_ns,
            source=intent.source,stamp=intent.stamp,detail=self.target_validator.last_detail))

    def _arms(self,now):
        if self.arm_recovery is not None:self.arm_recovery.service(now)
        s=self.supervisor
        for side,worker in self.workers.items():
            latest=s.channels[side].latest
            checked=self.checked_targets.get(side)
            if latest is not None and (checked is None or checked[0]is not latest):
                reason=self.target_validator.check(latest,self.last_observation.wrist_in_base(side),now,
                    track_position_lag=bool(self.gripper_control and not self.collision_recovery))
                self.checked_targets[side]=(latest,reason)
                if reason:self._reject_target(side,latest,reason,now)
            try:
                result=worker.poll()
                if result is not None and type(result)is not Result:raise ValueError('typed_ik_result_required')
            except Exception as error:
                self.pending.pop(side,None);self.body.brake(side);self.stats['ik_refusals']+=1
                self.events.append(dict(kind='ik_refusal',side=side,now=time.monotonic_ns(),reason='invalid_worker_result',error=type(error).__name__))
                continue
            pending=self.pending.get(side)
            if result is not None and pending is not None and result.identity==pending[0]:
                _,intent,submitted,deadline=pending; self.pending.pop(side,None)
                now=time.monotonic_ns()
                latest=s.channels[side].latest
                valid=(result.error is None and type(result.payload) is dict and type(result.deadline_ns)is int and result.deadline_ns==deadline and
                    type(result.started_ns)is int and type(result.finished_ns)is int and submitted<=result.started_ns<=result.finished_ns<=now and result.finished_ns<deadline and result.payload.get("accepted") is True and
                    s._intent_reason(intent,now) is None and latest is not None and
                    intent.sequence<=latest.sequence and intent.source.original<=latest.source.original and
                    result.payload.get("configuration")==self.configuration.identity and result.payload.get("model")==self.model.identity)
                if valid:
                    reason=self.target_validator.check_current(intent,self.last_observation.wrist_in_base(side),now)
                    if reason:self._reject_target(side,intent,reason,now);valid=False
                if valid:
                    try:self._replace(side,result.payload["target"],intent.source,now)
                    except (KeyError,ValueError,TypeError,OverflowError):valid=False
                if valid:
                    self.arm_intents[side]=intent; self.stats["targets"]+=1
                    s.channels[side].mode=MotionMode.ACTIVE
                else:
                    self.body.brake(side)
                    self.stats["ik_refusals"]+=1
                    self.events.append(dict(kind="ik_refusal",side=side,now=now,deadline=deadline,submitted=submitted,finished=result.finished_ns,error=result.error,payload=result.payload))
                self.last_ik[side]=dict(sequence=intent.sequence,observed_ns=now,source_ns=intent.source.earliest_ns,
                    submitted_ns=submitted,started_ns=result.started_ns,finished_ns=result.finished_ns,
                    accepted=valid,reason=(result.payload or {}).get('reason') if isinstance(result.payload,dict) else result.error)
            if pending is not None and now>=pending[3]:self.pending.pop(side,None)
            intent=s.channels[side].latest
            if (side not in self.pending and intent is not None and self.checked_targets.get(side)==(intent,None) and s._intent_reason(intent,now) is None and
                    intent.sequence!=self.submitted.get(side)):
                deadline=min(now+40_000_000,intent.source.earliest_ns+self.latency_profile.input_ns)
                self.serial+=1; identity=self.arm_recovery.identity(side,self.serial) if self.arm_recovery is not None else f"minimal-{side}-{self.serial}"
                job_intent=intent
                if self.gripper_control and not self.collision_recovery:
                    position,_=self.last_observation.wrist_in_base(side)
                    delta=np.asarray(intent.goal.position)-position
                    distance=np.linalg.norm(delta)
                    limit=self.target_validator.limits.position_jump_m
                    if distance>limit:
                        waypoint=position+delta*(.75*limit/distance)
                        job_intent=replace(intent,goal=replace(intent.goal,position=tuple(waypoint)))
                if worker.submit(Job(identity,deadline,dict(intent=job_intent,qpos=self.last_observation.qpos,
                        configuration=self.configuration.identity,deadline_ns=deadline,collision_recovery=self.collision_recovery))):
                    self.pending[side]=(identity,job_intent,now,deadline); self.submitted[side]=intent.sequence

    def _commands(self,now):
        if self.head.latest is not None and self.head.available(self.head.latest,now):
            h=self.head.latest
            if self.sources["head"] is not h.source:
                camera_speed=np.minimum(self.body_profile.reference_velocity[14:16],.5) if self.gripper_control else None
                self._replace("head",h.target,h.source,now,max_velocity=camera_speed)
        intent=self._fresh_body(now)
        if intent.source is None:return
        if intent.base_active:
            p=self.plant; o=self.last_observation
            setpoint=self.base.coordinated_request(intent.forward_m_s,intent.yaw_rad_s,
                body_reference=self.body.state,wheel_reference=self.wheels.state,
                measured_body=JointState.create(o.qpos[p.body_qids],o.qvel[p.body_dofs],o.qacc[p.body_dofs]),
                measured_wheels=JointState.create(o.qpos[p.wheel_qids],o.qvel[p.wheel_dofs],o.qacc[p.wheel_dofs]),
                root_velocity=o.qvel[:6],root_acceleration=o.qacc[:6])
            if setpoint.brake_before_steering:self.body.brake("steering")
            else:self._replace("steering",setpoint.steering,intent.source,now)
            if max(abs(v) for v in setpoint.drive_velocity)<1e-10:self.wheels.brake()
            else:
                try:
                    self.wheels.replace(setpoint.drive_velocity,intent.source.earliest_ns+self.latency_profile.input_ns,now)
                    self.wheel_budget=intent.source.earliest_ns+self.latency_profile.input_ns-now
                    self.wheel_source=intent.source
                except ValueError as error:
                    if "twist_change" not in str(error):raise
                    self.wheels.brake()
        if intent.torso_active and abs(intent.lift_m_s)>1e-12:
            # A bounded joint-position goal with the requested lift speed;
            # the ordinary generator slows at its endpoint, with no reserve proof.
            endpoint=self.body_profile.upper[16] if intent.lift_m_s>0 else self.body_profile.lower[16]
            self._replace("torso",[endpoint],intent.source,now,max_velocity=[abs(intent.lift_m_s)])

    def _park_eligible(self,now):
        # Disable increments calibration, while its exact original physical
        # health leases remain valid until their selected original-input deadline.
        op=self.operations.operation
        if self.actions is None or op is None or not self.operations.parking or not self.operations._healthy(now):return False
        old,current=op.request.context,op.admitted_context
        if old[:-1]!=current[:-1] or current[-1]!=old[-1]+1 or self.operations.context()!=current:return False
        if self._continuity()!=op.continuity:return False
        for name in ("focus:global","tracking:left","tracking:right"):
            cursor=self.actions._leases.get(name)
            if cursor is None or cursor.pressed is not True:return False
            stamp=cursor.stamp
            if ((stamp.session_epoch,cursor.source.clock_epoch,stamp.stop_generation,stamp.config_hash,stamp.model_hash,stamp.scene_revision)!=current[:-1]
                    or stamp.calibration_revision not in (old[-1],current[-1])
                    or not cursor.source.valid(now,self.supervisor.source_clock_epoch)
                    or cursor.source.upper_age(now)>=self.latency_profile.input_ns):return False
        return True

    def _park_presentation_frame(self,action,source,frame,now_ns):
        # Ordinary presentation keeps its existing clock-mapped wire deadline.
        if not self.operations.parking:return frame
        origin=self._park_health_origin
        if (self.profile.raw.get("park_presentation_deadline_policy")!="local_capture_original_action_bound_v1" or
                origin is None or self.operations.operation is not origin[0] or
                self.supervisor.operator_enabled or now_ns>=origin[0].deadline_ns or
                not self._park_eligible(now_ns) or source.original>=action.presented_frame.valid_until_ns):return None
        capture=self.supervisor.resolve_capture(frame.reference)
        if (type(capture)is not SourceTime or capture.clock_epoch!=self.supervisor.plant_clock_epoch or
                capture.earliest_ns!=capture.latest_ns or capture.original!=capture.earliest_ns or
                not capture.valid(now_ns,self.supervisor.plant_clock_epoch)):return None
        added=min(capture.original+self.latency_profile.video_ns,source.earliest_ns+self.latency_profile.input_ns,
            source.proof_expires_ns,capture.proof_expires_ns)
        deadline=min(capture.original+self.latency_profile.video_ns,capture.proof_expires_ns,
            max(frame.valid_until_ns,added))
        # Supervisor.present still checks original capture age, presentation
        # ordering, clock and identity. This cannot resume an aborted park.
        return replace(frame,valid_until_ns=deadline)

    def _park_health_continuity(self,action,expected,source,now_ns):
        """Only exact still-live health/view identities of this admitted park.

        Journal identity adaptation with unchanged original wire/source
        identity. No new motion, expiry, edge or operation lifetime is created.
        """
        origin=self._park_health_origin
        if (origin is None or self.profile.raw.get('park_health_continuity_policy')!='captured_true_edges_original_200ms_v1'or
                not self.operations.parking or self.operations.operation is not origin[0]or
                self.supervisor.operator_enabled or not self._park_eligible(now_ns)):
            return False
        if action.action_type=='presentation':
            captured=origin[1].get('focus:global')
            if (self.profile.raw.get('park_presentation_continuity_policy')!='captured_global_identity_original_freshness_v1'or
                    captured is None or action.channel!='global'or now_ns>=origin[0].deadline_ns or
                    action.stamp!=captured[0]or expected!=captured[1]):return False
            # This permits only identity reconciliation. The dispatcher still
            # maps the original frame and calls unchanged Supervisor.present.
            self.events.append(dict(kind='body_park_presentation_identity',action_id=action.action_id,
                sequence=action.sequence,source=source,original_stamp=action.stamp,
                internal_lease_stamp=expected,now_ns=now_ns,operation_generation=self.operations.generation,
                operation_admitted_ns=origin[0].admitted_ns,operation_deadline_ns=origin[0].deadline_ns))
            return True
        if action.action_type not in('focus','tracking')or action.pressed is not True:return False
        stream=action.action_type+':'+action.channel
        captured=origin[1].get(stream);lease=self.actions._leases.get(stream)
        if captured is None or lease is None:return False
        old,new,edge,edge_ns=captured
        if (action.stamp!=old or expected!=new or lease.stamp not in(old,new)or
                action.edge_generation!=edge or action.edge_source_ns!=edge_ns or
                lease.pressed is not True or lease.edge_generation!=edge or lease.edge_source_ns!=edge_ns or
                not lease.source.valid(now_ns,self.supervisor.source_clock_epoch)or
                lease.source.upper_age(now_ns)>=self.latency_profile.input_ns):
            return False
        self.events.append(dict(kind='body_park_health_continuity',action_id=action.action_id,
            sequence=action.sequence,stream=stream,source=source,original_stamp=action.stamp,
            internal_lease_stamp=expected,edge_generation=edge,edge_source_ns=edge_ns,
            previous_source=lease.source,now_ns=now_ns,operation_generation=self.operations.generation,
            operation_admitted_ns=origin[0].admitted_ns,operation_deadline_ns=origin[0].deadline_ns))
        return True

    def _fence(self,now, horizon=None):
        s=self.supervisor
        if self.actions:self.actions.tick(now)
        if self.collision_recovery and not self._recovery_valid(now if horizon is None else horizon):self._end_collision_recovery(now)
        if self.collision_hold is not None:
            self.body.brake();self.wheels.brake()
        s.tick(now)
        horizon=now if horizon is None else horizon
        if self.operations.parking:
            if (horizon<self.operations.operation.deadline_ns and
                    self.operations.check(now,eligible=self._park_eligible(horizon),continuity=self._continuity())):return
            self.operations.abort("park_horizon_or_health_lost",now)
        if not self._global_common(horizon):self.body.brake(); self.wheels.brake(); return
        # Latest ingress may be newer than the executing reference. It cannot
        # renew that reference's original source/proof or executor deadline.
        for name in ("head","torso","steering"):
            if self.body.mode(name)!="pursuit":continue
            source=self.sources[name]
            if (source is None or horizon>=self.body.deadline(name) or
                    not source.valid(horizon,s.source_clock_epoch) or source.upper_age(horizon)>=self.latency_profile.input_ns):
                self.body.brake(name)
        if self.wheels.reference.mode=="pursuit":
            source=self.wheel_source
            if (source is None or horizon>=self.wheels.reference.deadline_ns or
                    not source.valid(horizon,s.source_clock_epoch) or source.upper_age(horizon)>=self.latency_profile.input_ns):
                self.wheels.brake()
        for side in ("left","right"):
            intent=self.arm_intents[side]
            if self.body.mode(side)=="pursuit" and (intent is None or s._intent_reason(intent,horizon)):self.body.brake(side)
        if not (any(self.body.mode(n)=="pursuit" for n in ("head","torso","steering")) or self.wheels.reference.mode=="pursuit"):return
        if any(s._feedback_reason(n,horizon)is not None for n in s.channels):
            for name in ("head","torso","steering"):self.body.brake(name)
            self.wheels.brake();return
        if self.body.mode("head")=="pursuit" and not self.head.available(self.head.latest,horizon):self.body.brake("head")
        # These checks can only revoke pursuit. Entry remains gated by
        # _commands/_arms and every final original-time fence.
        if not (self.body.mode("steering")=="pursuit" or self.body.mode("torso")=="pursuit" or self.wheels.reference.mode=="pursuit"):return
        intent=self._fresh_body(now)
        if intent.source is not None and (intent.source.upper_age(horizon)>=self.latency_profile.input_ns or self.supervisor._execution_video_reason(self.body_frame,horizon)):
            self.body.brake("steering"); self.body.brake("torso"); self.wheels.brake(); return
        if not intent.base_active or abs(intent.forward_m_s)+abs(intent.yaw_rad_s)<1e-12:
            self.body.brake("steering"); self.wheels.brake()
        if not intent.torso_active or abs(intent.lift_m_s)<1e-12:self.body.brake("torso")

    def _bind_interval(self,fence_ns,body_reference=None,wheel_reference=None):
        o=self.last_observation;s=self.supervisor;support=self.plant.support_enabled
        axes=tuple((n,self.body.mode(n) if support else 'passive',self.body.deadline(n) if support else 0,
            (None if self.sources[n] is None and self.operations.operation is not None and
                self.body.deadline(n)==self.operations.operation.deadline_ns else self.budgets[n]) if support else 0,
            self.sources[n] if support else None,
            self.body.epoch,self.body._revisions[n]) for n in GROUPS)
        axes+=(("wheels",self.wheels.reference.mode if support else 'passive',
            self.wheels.reference.deadline_ns if support else 0,self.wheel_budget if support else 0,
            self.wheel_source if support else None,self.wheels.epoch,self.wheels.revision),)
        self.last_applied_interval=dict(prior_revision=o.revision,prior_sample_ns=o.sample_ns,
            prior_simulation_s=o.simulation_time_s,fence_ns=fence_ns,body_reference=body_reference,
            wheel_reference=wheel_reference,axes=axes,support_enabled=support,parking=self.operations.parking,
            park_deadline_ns=self.operations.operation.deadline_ns if self.operations.operation is not None else None,
            operation=self.operations.operation,operation_phase=self.operations.phase,operation_generation=self.operations.generation,
            operator_enabled=s.operator_enabled,stop_latched=s.stop_latched,session_epoch=s.session_epoch,
            healthy=s.healthy,focused=s.focused,clock_valid=s.clock_valid,connected=s.connected,
            generations=(s.stop_generation,s.scene_revision,s.calibration_revision,
                s.channels['left'].generation,s.channels['right'].generation),
            context=self.operations.context())
        self.last_applied_interval.update(collision_recovery=self.collision_recovery,recovery_y_source=self._recovery_y_source(fence_ns))

    @property
    def execution_artifacts(self):
        return execution_paths()

    def step(self, *, sink=None,health_ingress=None):
        self._poll_collision(submit=True)
        if not self.plant.support_enabled:
            result=self._step_python(sink=sink,health_ingress=health_ingress)
            if 'native_rows' not in result:self._poll_collision(submit=True)
            return result
        return self._step_native(sink=sink,health_ingress=health_ingress)

    def _step_native(self, *, sink=None,health_ingress=None,steps=20,cycle=None):
        if self.closed:raise RuntimeError('closed_owner')
        if cycle is None:
            started=time.monotonic_ns();cpu_started=time.thread_time_ns();previous_start=self.last_owner_start_ns;self.last_owner_start_ns=started
            first=self.last_observation;ingress_work_ns=ingress_calls=sink_work_ns=0
        else:
            started,cpu_started,previous_start,first,ingress_work_ns,ingress_calls,sink_work_ns=cycle
        native_first=self.last_observation
        def ingress():
            nonlocal ingress_work_ns,ingress_calls
            if health_ingress is not None:
                before=time.monotonic_ns();health_ingress(before);ingress_work_ns+=time.monotonic_ns()-before;ingress_calls+=1
        ingress();self._fence(time.monotonic_ns())
        now=time.monotonic_ns()
        if self._common(now):self._commands(now)
        if self._global_common(now):self._arms(now)
        if self.operations.parking and self.body.at_rest and self.wheels.at_rest:
            for name in ('left','right','head','torso'):
                if not self.body.stationary_at(name,self.plant.park_position[INDICES[name]]):
                    self.body.replace(name,self.plant.park_position[INDICES[name]],self.operations.operation.deadline_ns,now)
                    self.sources[name]=None;self.budgets[name]=0
        self._snapshot_collision()
        if self.operations.parking:
            contact=self.collision.check_park_hand_floor(self.last_observation.qpos)
            if not contact.accepted:self._collision_hold(contact,time.monotonic_ns())
        if (self.collision_monitor is None and not self.collision_result.accepted and not self.collision_recovery
                and not (self.directional_collision and self.collision_result.reason=='collision_threshold')):
            self._collision_hold(self.collision_result,time.monotonic_ns())
        ingress();now=time.monotonic_ns();self._fence(now,now+2_000_000);self.native.flush()
        self._bind_interval(time.monotonic_ns());snapshot=self.last_applied_interval
        now=time.monotonic_ns();self._fence(now,now+2_000_000);self.native.flush()
        # Export/binding never grants a later generation. Native original-time
        # and atomic fences remain between these allocations and every interval.
        self._bind_interval(time.monotonic_ns());snapshot=self.last_applied_interval
        now=time.monotonic_ns();self._fence(now,now+2_000_000);self.native.flush()
        inline_collision = getattr(self.collision_monitor,'inline',False)
        if inline_collision:
            self._poll_collision(submit=True)
            if self.collision_coverage.hold:self.native.flush()
        # Refresh scalar lifecycle fields after the final binding fence. Native
        # clocks and atomics still check the actual actuation horizon.
        s=self.supervisor;snapshot=dict(snapshot);snapshot.update(operator_enabled=s.operator_enabled,stop_latched=s.stop_latched,
            healthy=s.healthy,focused=s.focused,clock_valid=s.clock_valid,connected=s.connected,session_epoch=s.session_epoch,
            generations=(s.stop_generation,s.scene_revision,s.calibration_revision,s.channels['left'].generation,s.channels['right'].generation),
            parking=self.operations.parking,operation=self.operations.operation,operation_phase=self.operations.phase,
            operation_generation=self.operations.generation,context=self.operations.context())
        collision_gate=None
        if self.collision_monitor is not None:
            c=self.collision_coverage
            coverage_deadline=self._collision_deadline(c,time.monotonic_ns())
            self.native.driver.set_collision_coverage(coverage_deadline)
            collision_gate=dict(kind='collision_gate',original_ns=time.monotonic_ns(),
                first_revision=native_first.revision,coverage=c,coverage_deadline_ns=coverage_deadline,
                monitor=self.collision_monitor.evidence(),collision_recovery=self.collision_recovery,
                recovery_y_source=self._recovery_y_source(time.monotonic_ns()))
        def collision_checkpoint(sample):
            # Recheck between bounded native chunks and pass the deadline of
            # the latest measured state to the native executor.
            self._poll_collision(submit=inline_collision)
            c=self.collision_coverage
            coverage_deadline=self._collision_deadline(c,time.monotonic_ns())
            self.native.driver.set_collision_coverage(coverage_deadline)
            if collision_gate is not None:
                collision_gate.setdefault('midcycle_checkpoints',[]).append(dict(
                    step_count=sample['step_count'],revision=sample['revision'],sample_ns=sample['sample_ns'],
                    polled_ns=time.monotonic_ns(),coverage=c,
                    latest_attempt=self.collision_monitor.evidence().get('latest_attempt')))
            if c is not None and c.hold:self.native.flush()
            if not inline_collision and sample['revision']>self.collision_submitted_revision:
                submitted=self.collision_monitor.submit(sample['qpos'],sample_ns=sample['sample_ns'],
                    revision=sample['revision'],simulation_s=sample['simulation_s'],now_ns=time.monotonic_ns())
                if submitted:self.collision_submitted_revision=sample['revision']
                else:
                    self._poll_collision()
                    c=self.collision_coverage
                    deadline=self._collision_deadline(c,time.monotonic_ns())
                    self.native.driver.set_collision_coverage(deadline);self.native.flush()
        self._update_grippers(time.monotonic_ns())
        row=self.native.driver.run(steps=steps,
            checkpoint=collision_checkpoint if self.collision_monitor is not None else None)
        entries=list(self.native.measurements(row))
        if collision_gate is not None:
            collision_gate['final_revision']=self.plant.revision;self.events.append(collision_gate)
        if entries:self.native.sync(entries[-1][4],entries[-1][5])
        prior=native_first
        for measured,verdict,br,wr,values,stamps in entries:
            bound=dict(snapshot);bound.update(prior_revision=prior.revision,prior_sample_ns=prior.sample_ns,
                prior_simulation_s=prior.simulation_time_s,fence_ns=int(stamps[0]),body_reference=br,wheel_reference=wr)
            axes=[]
            for g,(name,mode,deadline,budget,source,epoch,revision) in enumerate(snapshot['axes']):
                indices=list(range(23))[IX_NATIVE[g]];j=indices[0];codes=[int(stamps[143+k])for k in indices]
                mode='pursuit'if 1 in codes else'braking'if 2 in codes else'hold';deadline=int(stamps[5+6*j]);remaining=int(stamps[5+6*j+1])
                park=bool(bound['parking']and bound['operation']is not None and deadline==bound['operation'].deadline_ns and self.native.sources[g]is None)
                budget=None if park else remaining+(2_000_000 if mode=='pursuit'else 0)
                axes.append((name,mode,deadline,budget,self.native.sources[g],epoch,revision))
            bound['axes']=tuple(axes);self.last_applied_interval=bound;self.last_observation=measured.original;self.stats['substeps']+=1
            if int(stamps[2])&128:self._collision_hold(CollisionResult(False,'collision_coverage_expired','measured'),time.monotonic_ns())
            if not verdict.accepted:
                details = dict(revision=measured.original.revision,reasons=verdict.reasons)
                if 'body_velocity' in verdict.reasons:
                    p = self.plant
                    mj = self.model.mj
                    dofs = np.r_[p.body_dofs,p.wheel_dofs]
                    velocities = measured.original.qvel[dofs]
                    limits = self.native.driver.caps[:,5]
                    details['overspeed'] = [
                        dict(joint=mj.joint(mj.dof_jntid[dof]).name,
                             velocity=float(value), limit=float(limit))
                        for dof,value,limit in zip(dofs,velocities,limits) if abs(value)>limit+1e-8
                    ]
                if 'body_joint_position' in verdict.reasons:
                    p = self.plant
                    mj = self.model.mj
                    details['outside_travel'] = [
                        dict(joint=mj.joint(joint).name, position=float(value),
                             lower=float(lower), upper=float(upper))
                        for joint, value in zip(p.body_jids, measured.body.position)
                        for lower, upper in [mj.jnt_range[joint]] if not lower <= value <= upper
                    ]
                self.external_fault('measured_numerical_limits',time.monotonic_ns(),details)
            if sink is not None:
                before=time.monotonic_ns();sink(measured,verdict,br,wr);sink_work_ns+=time.monotonic_ns()-before
            prior=measured.original
        if entries:
            self._observe(entries[-1][0].original,processed_now=time.monotonic_ns());self.guard._remember(entries[-1][0])
        if row['fault']&64:self.external_fault('native_reference_point_rejected',time.monotonic_ns(),
            dict(retained_rows=len(entries),reference=self.native.driver.rejected_reference()))
        self._poll_collision(submit=True)
        ingress();now=time.monotonic_ns();self._fence(now)
        if self._global_common(now):self._arms(now)
        self.operations.update(now,eligible=self._park_eligible(now),continuity=self._continuity(),references_at_rest=self.body.at_rest and self.wheels.at_rest)
        completed=time.monotonic_ns();final=self.last_observation
        return dict(owner_started_ns=started,owner_completed_ns=completed,owner_start_gap_ns=None if previous_start is None else started-previous_start,
            work_ns=completed-started,thread_cpu_ns=time.thread_time_ns()-cpu_started,simulation_s=self.plant.data.time,
            first_revision=first.revision,final_revision=final.revision,first_sample_ns=first.sample_ns,final_sample_ns=final.sample_ns,
            first_simulation_s=first.simulation_time_s,final_simulation_s=final.simulation_time_s,
            ingress_work_ns=ingress_work_ns,ingress_calls=ingress_calls,sink_work_ns=sink_work_ns,native_rows=len(entries))

    def _step_python(self, *, sink=None,health_ingress=None):
        """Motor-off intervals only; Enable hands remaining intervals to native."""
        if self.closed:raise RuntimeError("closed_owner")
        started=time.monotonic_ns();cpu_started=time.thread_time_ns()
        previous_start=self.last_owner_start_ns;self.last_owner_start_ns=started
        first=self.last_observation;ingress_work_ns=ingress_calls=sink_work_ns=0
        def ingress():
            nonlocal ingress_work_ns,ingress_calls
            if health_ingress is not None:
                before=time.monotonic_ns();health_ingress(before)
                ingress_work_ns+=time.monotonic_ns()-before;ingress_calls+=1
        def handoff(remaining):
            return self._step_native(sink=sink,health_ingress=health_ingress,steps=remaining,
                cycle=(started,cpu_started,previous_start,first,ingress_work_ns,ingress_calls,sink_work_ns))
        ingress()
        if self.plant.support_enabled:return handoff(20)
        self._fence(time.monotonic_ns())
        for index in range(20):
            ingress()
            if self.plant.support_enabled:return handoff(20-index)
            self._fence(time.monotonic_ns(),time.monotonic_ns()+2_000_000)
            self._bind_interval(time.monotonic_ns())
            measured=self.plant.step();verdict=self.guard.check(measured,measured.body,measured.wheels)
            for name in GROUPS:self.budgets[name]=max(0,self.budgets[name]-2_000_000)
            self.wheel_budget=max(0,self.wheel_budget-2_000_000)
            self.stats["substeps"]+=1;self._observe(measured.original)
            if not verdict.accepted:
                self.external_fault("measured_numerical_limits",measured.original.sample_ns,dict(revision=measured.original.revision,reasons=verdict.reasons))
            if sink is not None:
                before=time.monotonic_ns();sink(measured,verdict,self.body.state,self.wheels.state)
                sink_work_ns+=time.monotonic_ns()-before
        now=time.monotonic_ns()
        self.operations.update(now,eligible=self._park_eligible(now),continuity=self._continuity(),references_at_rest=self.body.at_rest and self.wheels.at_rest)
        completed=time.monotonic_ns();final=self.last_observation
        return dict(owner_started_ns=started,owner_completed_ns=completed,
            owner_start_gap_ns=None if previous_start is None else started-previous_start,
            work_ns=completed-started,thread_cpu_ns=time.thread_time_ns()-cpu_started,
            simulation_s=self.plant.data.time,first_revision=first.revision,final_revision=final.revision,
            first_sample_ns=first.sample_ns,final_sample_ns=final.sample_ns,
            first_simulation_s=first.simulation_time_s,final_simulation_s=final.simulation_time_s,
            ingress_work_ns=ingress_work_ns,ingress_calls=ingress_calls,sink_work_ns=sink_work_ns)

    def external_fault(self,reason,now_ns,details=None):
        if type(reason) is not str or not reason:raise ValueError("explicit_fault_reason")
        if not any(f.get("reason")==reason for f in self.faults):
            if len(self.faults)<256:
                original=self.last_observation
                self.faults.append(dict(reason=reason,now_ns=now_ns,details=details,
                    physics_revision=original.revision,sample_ns=original.sample_ns,
                    simulation_s=original.simulation_time_s))
        self.body.brake(); self.wheels.brake(); self.pending.clear()
        self.operations.abort(reason,now_ns)
        self.supervisor.set_health(now_ns,healthy=False)

    def retire_dispatcher(self,dispatcher):
        s=self.supervisor
        if dispatcher is not self.actions or s.healthy or (s.connected and not s.stop_latched):
            raise ValueError("dispatcher_retirement_requires_fenced_session")
        self.body.brake(); self.wheels.brake(); self.head.withdraw(); self.body_inputs.withdraw()
        self.base.withdraw(); self.pending.clear(); self.submitted.clear(); self.actions=None

    def __enter__(self):return self
    def __exit__(self,*_):self.close()

    def close(self):
        if self.closed:return self.cleanup
        # Publish incomplete ownership before marking closed. A later close
        # never repeats an uncertain destructor or presents an empty receipt.
        names=(['native_context'] if self.native is not None else [])
        names+=(['arm_recovery'] if self.arm_recovery is not None else [])
        names+=list(self.workers)
        names+=(['collision'] if self.collision_monitor is not None else [])
        self.cleanup=dict(cleanup_status='in_progress',unattempted=names)
        self._cleanup_exception=None;self._cleanup_exceptions=[];self.closed=True
        failures=[]
        def starting(name):
            self.cleanup[name]=dict(status='close_in_progress')
            self.cleanup['unattempted'].remove(name)
        def failed(name,error):
            failures.append((name,error));self._cleanup_exceptions.append((name,error))
            self.cleanup[name]=dict(status='uncertain_not_retried',error=repr(error))
        if self.native is not None:
            starting('native_context');native=self.native;self.native=None
            try:native.close()
            except BaseException as error:
                self._uncertain_native=native;failed('native_context',error)
            else:del self.cleanup['native_context']
        self.recovery_cleanup=None
        if self.arm_recovery is not None:
            starting('arm_recovery')
            try:
                self.recovery_cleanup=self.arm_recovery.close()
                if not self.recovery_cleanup['complete']:
                    failed('arm_recovery',RuntimeError('arm_worker_recovery_shutdown_incomplete'))
                else:del self.cleanup['arm_recovery']
            except BaseException as error:failed('arm_recovery',error)
        for name,worker in self.workers.items():
            starting(name)
            try:self.cleanup[name]=worker.close()
            except BaseException as error:failed(name,error)
        if self.collision_monitor is not None:
            starting('collision')
            try:self.cleanup['collision']=self.collision_monitor.close()
            except BaseException as error:failed('collision',error)
        if failures:
            self.cleanup['cleanup_status']='incomplete'
            self.cleanup['cleanup_failures']=[dict(component=name,error=repr(error)) for name,error in failures]
            self._cleanup_exception=failures[0][1]
            raise self._cleanup_exception
        del self.cleanup['cleanup_status'];del self.cleanup['unattempted']
        return self.cleanup
