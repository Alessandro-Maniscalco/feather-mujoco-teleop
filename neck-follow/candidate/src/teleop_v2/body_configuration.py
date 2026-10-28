"""Exact prospective MuJoCo owner configuration, separate from old admission."""
from dataclasses import asdict,dataclass
import hashlib,json,math
from pathlib import Path
import numpy as np
from .body_inputs import BodyInputPolicy
from .body_limits import BodyMotionProfile
from .body_dynamics import DynamicsLimits
from .body_plant import BodyPlant
from .model import SimulationProfile,finite_vector
from .wheel_geometry import POLICY


@dataclass(frozen=True)
class BodyConfiguration:
    files: tuple
    initial_qpos: tuple
    park_position: tuple
    controls: BodyInputPolicy
    root_errors: tuple = ()
    guard_backend: str = 'python_v1'
    arm_control_policy: str = 'resolved_rate_v1'
    park_activation_cycles: int = 1
    root_pose_error_policy: str = 'independent_pair_v1'
    disabled_hold_policy: str = 'fixed_initial_hold_v1'
    scheduling_policy: str = 'serialized_fair_v1'
    enable_proof_policy: str = 'stationary_8ms_10ms_v1'
    actuation_timing_policy: str = 'current_reference_interval_v1'

    motion_policy: str = 'certified_segments_v1'

    @classmethod
    def create(cls,arm_profile,body_profile,dynamics_profile,initial_qpos,park_position,controls,*,root_errors=(),guard_backend='python_v1',arm_control_policy='resolved_rate_v1',park_activation_cycles=1,root_pose_error_policy='independent_pair_v1',disabled_hold_policy='fixed_initial_hold_v1',scheduling_policy='serialized_fair_v1',enable_proof_policy='stationary_8ms_10ms_v1',actuation_timing_policy='current_reference_interval_v1',motion_policy='certified_segments_v1'):
        if type(controls)is not BodyInputPolicy:
            raise ValueError('explicit_body_control_profile_required')
        files=tuple((str(Path(p).resolve()),hashlib.sha256(Path(p).read_bytes()).hexdigest())
            for p in (arm_profile,body_profile,dynamics_profile))
        result=cls(files,tuple(float(x)for x in initial_qpos),tuple(float(x)for x in park_position),controls,root_errors,guard_backend,arm_control_policy,park_activation_cycles,root_pose_error_policy,disabled_hold_policy,scheduling_policy,enable_proof_policy,actuation_timing_policy,motion_policy)
        result.load();return result

    def load(self):
        if type(self.motion_policy)is not str or self.motion_policy not in('certified_segments_v1','guarded_targets_v1'):
            raise ValueError('explicit_body_motion_policy_required')
        if (type(self.files)is not tuple or len(self.files)!=3 or type(self.controls)is not BodyInputPolicy or
                type(self.guard_backend)is not str or self.guard_backend not in ('python_v1','native_numeric_v1')or
                type(self.arm_control_policy)is not str or self.arm_control_policy not in('resolved_rate_v1','ik_position_v1')or
                type(self.root_pose_error_policy)is not str or self.root_pose_error_policy not in('independent_pair_v1','fixed_world_floor_v1')or
                type(self.disabled_hold_policy)is not str or self.disabled_hold_policy not in('fixed_initial_hold_v1','proved_passive_hold_v1')or
                type(self.scheduling_policy)is not str or self.scheduling_policy not in('serialized_fair_v1','arm_body_batch_v1','end_cycle_serialized_v1','end_cycle_arm_body_batch_v1','end_cycle_bilateral_v1','end_cycle_complete_batch_v1')or
                type(self.enable_proof_policy)is not str or self.enable_proof_policy not in('stationary_8ms_10ms_v1','stationary_16ms_20ms_v1')or
                type(self.actuation_timing_policy)is not str or self.actuation_timing_policy not in('current_reference_interval_v1','observed_control_interval_v2')or
                type(self.park_activation_cycles)is not int or self.park_activation_cycles not in(1,2,4)or
                any(type(record)is not tuple or len(record)!=2 or any(type(x)is not str for x in record)
                    for record in self.files)or
                any(hashlib.sha256(Path(path).read_bytes()).hexdigest()!=sha for path,sha in self.files)):
            raise ValueError('exact_body_configuration_input_bytes_required')
        arm=SimulationProfile.load(self.files[0][0]);body=BodyMotionProfile.load(self.files[1][0])
        if arm.raw.get('body_ordinary_coupling_policy')is not None and (
                self.scheduling_policy!='end_cycle_complete_batch_v1'or self.arm_control_policy!='ik_position_v1'):
            raise ValueError('independent_auxiliary_requires_complete_position_schedule')
        if arm.raw.get('body_recovery_schedule_policy')is not None and self.scheduling_policy!='end_cycle_complete_batch_v1':
            raise ValueError('arm_recovery_requires_complete_batch_schedule')
        if arm.raw.get('candidate_idle_poll_policy')is not None and self.scheduling_policy!='end_cycle_complete_batch_v1':
            raise ValueError('idle_poll_requires_complete_batch_schedule')
        if (arm.raw['executor_period_s']!=body.executor_period_s or arm.raw['physics_period_s']!=body.physics_period_s):
            raise ValueError('body_and_authority_periods_must_match')
        if self.scheduling_policy in('end_cycle_bilateral_v1','end_cycle_complete_batch_v1')and self.arm_control_policy!='ik_position_v1':
            raise ValueError('bilateral_schedule_requires_explicit_position_policy')
        if self.scheduling_policy.startswith('end_cycle_')and (
                arm.raw.get('candidate_commit_phase')!='end_of_submission_cycle_v1'or
                arm.raw.get('candidate_idle_poll_policy')!='nonblocking_same_activation_v2'and (
                    type(arm.raw.get('candidate_commit_offset_s'))not in(int,float)or
                    not 0<arm.raw['candidate_commit_offset_s']<body.executor_period_s)):
            raise ValueError('end_cycle_schedule_requires_explicit_bounded_commit_slot')
        if 'body_end_control_policy'in arm.raw and arm.raw['body_end_control_policy']!='bounded_wheel_reaction_v1':
            raise ValueError('explicit_body_end_control_policy_required')
        if arm.raw.get('body_end_control_policy')is not None and self.actuation_timing_policy!='observed_control_interval_v2':
            raise ValueError('wheel_reaction_requires_observed_interval_v2')
        if self.motion_policy=='guarded_targets_v1'and (self.arm_control_policy!='ik_position_v1'or body.executor_period_s!=.04 or body.physics_period_s!=.002):
            raise ValueError('guarded_targets_require_explicit_40ms_position_configuration')
        dynamics=DynamicsLimits.load(self.files[2][0]);park=finite_vector(self.park_position,20,'park')
        if (type(self.root_errors)is not tuple or len(self.root_errors)not in(0,2)or
                any(type(x)not in(int,float)or not math.isfinite(x)for x in self.root_errors)or
                self.root_errors and(self.root_errors[0]<arm.raw['scene_translation_error_m']or
                    self.root_errors[1]<arm.raw['scene_rotation_error_rad'])):
            raise ValueError('explicit_root_uncertainty_cannot_silently_narrow')
        if (type(self.initial_qpos)is not tuple or not self.initial_qpos or
                any(type(x)is not float or not math.isfinite(x)for x in self.initial_qpos)or
                self.controls.forward_m_s>dynamics.root.linear_velocity_m_s or
                self.controls.yaw_rad_s>dynamics.root.angular_velocity_rad_s or
                self.controls.lift_m_s>body.reference_velocity[16]):
            raise ValueError('finite_si_body_controls_and_declared_initial_condition_required')
        return arm,body,dynamics,park

    def plant(self):
        arm,body,dynamics,park=self.load()
        plant=BodyPlant(arm,body,self.initial_qpos,park,wheel_geometry_policy=POLICY,
            timing_policy=self.actuation_timing_policy,coupling_policy='measured_root_wheel_coupling_v1',
            drive_limits=dynamics.wheels,
            end_control_policy=arm.raw.get('body_end_control_policy','unshaped_v1'),
            root_limits=dynamics.root if arm.raw.get('body_end_control_policy')=='bounded_wheel_reaction_v1'else None)
        if np.any(abs(plant.data.qpos[plant.body_qids[:17]]-park[:17])>body.tracking_error[:17]):
            raise ValueError('explicit_down_parked_startup_condition_required')
        return plant

    def geometry(self,model):
        from .body_geometry import BodyGeometry
        return BodyGeometry(model,root_pose_error_policy=self.root_pose_error_policy,
            native_box_policy=model.profile.raw.get('body_geometry_native_policy','checked_per_call_v1'),**(dict(root_translation_error_m=self.root_errors[0],
            root_rotation_error_rad=self.root_errors[1])if self.root_errors else{}))

    @property
    def identity(self):
        configuration=asdict(self)
        if self.motion_policy=='certified_segments_v1':configuration.pop('motion_policy')
        # Preserve the exact legacy identity for its unchanged algorithms. New
        # policies remain explicit and receive separate authority namespaces.
        if self.arm_control_policy=='resolved_rate_v1':configuration.pop('arm_control_policy')
        if self.park_activation_cycles==1:configuration.pop('park_activation_cycles')
        if self.root_pose_error_policy=='independent_pair_v1':configuration.pop('root_pose_error_policy')
        if self.disabled_hold_policy=='fixed_initial_hold_v1':configuration.pop('disabled_hold_policy')
        if self.scheduling_policy=='serialized_fair_v1':configuration.pop('scheduling_policy')
        if self.enable_proof_policy=='stationary_8ms_10ms_v1':configuration.pop('enable_proof_policy')
        if self.actuation_timing_policy=='current_reference_interval_v1':configuration.pop('actuation_timing_policy')
        record=dict(schema='prospective-complete-body-owner-v1',plant='mujoco-only',
            qualification='NOT_ADMITTED_OPERATOR_PROFILE',configuration=configuration,
            binding=self.controls.binding,steering='sdk-strict-stop-roll-before-heading-v2',
            scheduling=('serialized-left-right-body-next-cycle-v1'if self.park_activation_cycles==1 else
                'ordinary-next-cycle-local-park-two-cycles-v1'if self.park_activation_cycles==2 else
                'ordinary-next-cycle-local-park-four-cycles-v1'),
            enable_proof=('stationary-native-8ms-deadline-10ms-admission-v1'if self.enable_proof_policy=='stationary_8ms_10ms_v1'else 'stationary-native-16ms-deadline-20ms-admission-v1'),
            feedback='owner-boundaries-plus-exact-2ms-rest-retraction-v1',
            reference='source_and_simulation_budget_v2',wheel_geometry=POLICY,
            head='gravity_pitch_yaw_reference_v2',disable='latched-finite-park-20s-v1')
        return hashlib.sha256(json.dumps(record,sort_keys=True,allow_nan=False).encode()).hexdigest()
