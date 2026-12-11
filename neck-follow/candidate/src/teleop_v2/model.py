"""Pinned C-Arm model, measured FK and bounded per-arm IK. No plant writes."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pinocchio as pin

PROJECT = Path(__file__).resolve().parents[2]
SIDES = ("left", "right")


def finite_vector(value, size, label="vector"):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"Invalid finite {label}")
    return result.copy()


@dataclass(frozen=True)
class SimulationProfile:
    raw: dict

    @classmethod
    def load(cls, path=None):
        raw = json.loads(Path(path or PROJECT / "profiles/simulation.json").read_text())
        from .owner_pacing import validate as validate_owner_pacing
        validate_owner_pacing(raw)
        if 'operator_control_delivery_policy'in raw and raw['operator_control_delivery_policy']!='owned_native_control_v1':
            raise ValueError('explicit_owned_control_delivery_required')
        if 'operator_ack_return_policy'in raw and (
                raw['operator_ack_return_policy']!='ordered-stream-receipts-v1' or
                raw.get('operator_ordinary_transport_policy')!='ordered-websocket-v1'):
            raise ValueError('explicit_stream_ack_return_policy_required')
        if "operator_image_detail"in raw:
            from .image_detail import selected_plan
            selected_plan(raw)
        if ('operator_ingress_policy'in raw and raw['operator_ingress_policy']!='complete_owned_ingress_before_expiry_v1'):
            raise ValueError('explicit_owned_ingress_batch_policy_required')
        if 'operator_park_policy'in raw and raw['operator_park_policy']!='arms_then_head_torso_v1':
            raise ValueError('explicit_park_sequence_required')
        if ('operator_frame_poll_policy'in raw and raw['operator_frame_poll_policy']not in ('distinct_packet_no_idle_v1','distinct_frame_long_poll40_v1','distinct_frame_long_poll40_idle_cycle16_v1','distinct_frame_long_poll40_lookahead1_v1')):
            raise ValueError('explicit_frame_poll_policy_required')
        if 'operator_media_codec'in raw:
            if raw['operator_media_codec']!='annexb_intra_h264_16m_v1' or raw.get('operator_media_quality')!='detail_640_v1':
                raise ValueError('explicit_avc_media_raster_required')
        if 'operator_avc_upload_policy'in raw and (
                raw['operator_avc_upload_policy']not in('direct_video_frame_v1','owned_rgba_v1')or
                raw.get('operator_media_codec')!='annexb_intra_h264_16m_v1'):
            raise ValueError('explicit_avc_upload_policy_required')
        if ('operator_streaming_policy'in raw and raw['operator_streaming_policy']!='acquired_input_frame_witness_v1'):
            raise ValueError('explicit_streaming_input_policy_required')
        if 'operator_state_witness_policy'in raw and (
                raw['operator_state_witness_policy']!='pose_true_edge_generations_v2'or
                raw.get('operator_streaming_policy')!='acquired_input_frame_witness_v1'):
            raise ValueError('explicit_pose_state_witness_profile_required')
        if 'operator_handoff_witness_policy' in raw and (
                raw['operator_handoff_witness_policy']!='overlapping_original_true_edges_v1' or
                raw.get('operator_state_witness_policy')!='pose_true_edge_generations_v2' or
                raw.get('operator_ingress_policy')!='complete_owned_ingress_before_expiry_v1'):
            raise ValueError('explicit_overlapping_original_handoff_profile_required')
        if 'y_release_policy' in raw and raw['y_release_policy']!='completed_release_same_authority_v1':
            raise ValueError('explicit_completed_y_release_profile_required')
        if 'y_hold_policy' in raw and (
                raw['y_hold_policy']!='owned_original_overlap_disable_hold_v1' or
                raw.get('operator_control_delivery_policy')!='owned_native_control_v1' or
                raw.get('operator_handoff_witness_policy')!='overlapping_original_true_edges_v1' or
                raw.get('y_release_policy')!='completed_release_same_authority_v1'):
            raise ValueError('explicit_owned_disable_hold_profile_required')
        if 'initial_alignment_policy' in raw and raw['initial_alignment_policy']!='enable_reserved_revision_exact500ms_v1':
            raise ValueError('explicit_initial_alignment_profile_required')
        if 'enable_health_continuity_policy' in raw and (
                raw['enable_health_continuity_policy']!='captured_true_edges_original_200ms_fixed500ms_v1' or
                raw.get('operator_handoff_witness_policy')!='overlapping_original_true_edges_v1'):
            raise ValueError('explicit_enable_health_continuity_profile_required')
        if 'base_steering_entry_policy'in raw and raw['base_steering_entry_policy']!='rolling_planar_speed_v1':
            raise ValueError('explicit_steering_entry_profile_required')
        if ('execution_video_policy'in raw and(raw['execution_video_policy']!='current_display_after_admission_v1'or
                raw.get('operator_streaming_policy')!='acquired_input_frame_witness_v1')):
            raise ValueError('explicit_execution_video_policy_required')
        if('unchanged_body_command_policy'in raw and raw['unchanged_body_command_policy']!='original_200ms_v1'):
            raise ValueError('explicit_unchanged_body_command_policy_required')
        if('park_deadline_retry_policy'in raw and raw['park_deadline_retry_policy']!='two_attempts_original_20s_v1'):
            raise ValueError('explicit_park_deadline_retry_policy_required')
        if('park_health_continuity_policy'in raw and raw['park_health_continuity_policy']!='captured_true_edges_original_200ms_v1'):
            raise ValueError('explicit_park_health_continuity_policy_required')
        if 'park_presentation_continuity_policy' in raw and (
                raw['park_presentation_continuity_policy']!='captured_global_identity_original_freshness_v1' or
                raw.get('park_health_continuity_policy')!='captured_true_edges_original_200ms_v1'):
            raise ValueError('explicit_park_presentation_continuity_policy_required')
        if 'park_presentation_deadline_policy' in raw and (
                raw['park_presentation_deadline_policy']!='local_capture_original_action_bound_v1' or
                raw.get('park_presentation_continuity_policy')!='captured_global_identity_original_freshness_v1' or
                raw.get('park_health_continuity_policy')!='captured_true_edges_original_200ms_v1'):
            raise ValueError('explicit_park_presentation_deadline_policy_required')
        if {'candidate_idle_poll_policy','candidate_idle_poll_interval_ns'}.intersection(raw):
            from .domain import OWNER40_INFLIGHT_POLICY
            idle=raw.get('candidate_idle_poll_policy')
            bounded=(idle=='bounded_same_activation_v1'and
                type(raw.get('candidate_idle_poll_interval_ns'))is int and
                raw['candidate_idle_poll_interval_ns']==1_000_000 and raw.get('candidate_commit_offset_s')==.034)
            nonblocking=(idle=='nonblocking_same_activation_v2'and
                'candidate_idle_poll_interval_ns'not in raw and 'candidate_commit_offset_s'not in raw and
                raw.get('candidate_admission_policy')==OWNER40_INFLIGHT_POLICY)
            if (not(bounded or nonblocking)or raw.get('executor_period_s')!=.04 or
                    raw.get('candidate_commit_phase')!='end_of_submission_cycle_v1'):
                raise ValueError('explicit_same_activation_idle_poll_required')
        if 'supported_arm_rest_policy'in raw and (
                raw['supported_arm_rest_policy']!='acceleration_point2_v1'or
                raw.get('stationary_velocity_rad_s')!=.002 or
                type(raw.get('stationary_acceleration_rad_s2'))is not float or
                raw['stationary_acceleration_rad_s2']!=.2):
            raise ValueError('explicit_supported_arm_rest_profile_required')
        if 'body_curve_search_policy'in raw and (
                raw['body_curve_search_policy']not in('owner_period_first_v1','half_first_v1','arm_head_half_body_full_v1','arm_two_cycle_head_half_body_full_v1','arm_two_cycle_head_full_body_full_v1')or raw.get('executor_period_s')!=.04):
            raise ValueError('explicit_body_curve_search_profile_required')
        if 'body_geometry_native_policy'in raw and (
                raw['body_geometry_native_policy']!='owned_immutable_constants_v1'or raw.get('executor_period_s')!=.04):
            raise ValueError('explicit_owned_body_geometry_profile_required')
        if 'body_fallback_coupling_policy'in raw and (
                type(raw['body_fallback_coupling_policy'])is not str or
                raw['body_fallback_coupling_policy']!='independent_arms_v1'or raw.get('executor_period_s')!=.04):
            raise ValueError('explicit_body_fallback_coupling_profile_required')
        if 'body_auxiliary_submission_policy'in raw and (
                type(raw['body_auxiliary_submission_policy'])is not str or
                raw['body_auxiliary_submission_policy']not in('completed_boundary_pipeline_v1','completed_boundary_head_pipeline_v1')or
                raw.get('body_ordinary_coupling_policy')!=('independent_head_fair_v1'if raw['body_auxiliary_submission_policy']=='completed_boundary_head_pipeline_v1'else'independent_auxiliary_fair_v1')or
                raw.get('candidate_idle_poll_policy')!='nonblocking_same_activation_v2'or raw.get('executor_period_s')!=.04):
            raise ValueError('explicit_completed_boundary_auxiliary_policy_required')
        if 'body_ordinary_coupling_policy'in raw and (
                type(raw['body_ordinary_coupling_policy'])is not str or
                raw['body_ordinary_coupling_policy']not in('independent_auxiliary_fair_v1','independent_head_fair_v1','optional_head_complete_batch_v1')or raw.get('executor_period_s')!=.04 or
                raw['body_ordinary_coupling_policy']=='independent_head_fair_v1'and raw.get('body_auxiliary_submission_policy')!='completed_boundary_head_pipeline_v1'or
                raw['body_ordinary_coupling_policy']=='optional_head_complete_batch_v1'and
                ('body_auxiliary_submission_policy'in raw or raw.get('candidate_idle_poll_policy')!='nonblocking_same_activation_v2')):
            raise ValueError('explicit_body_ordinary_coupling_policy_required')
        if 'body_recovery_schedule_policy'in raw and (
                raw['body_recovery_schedule_policy']!='one_independent_arm_first_then_fair_v1'or
                raw.get('body_fallback_coupling_policy')!='independent_arms_v1'or raw.get('executor_period_s')!=.04):
            raise ValueError('explicit_body_recovery_schedule_required')
        if ('operator_browser_decode_policy'in raw and raw['operator_browser_decode_policy']!='off_main_rgba_v1'):
            raise ValueError('explicit_browser_decode_policy_required')
        if ('operator_png_policy'in raw and raw['operator_png_policy']!='unfiltered_v1'):
            raise ValueError('explicit_png_encoding_policy_required')
        if ('operator_desktop_sampling_policy'in raw and raw['operator_desktop_sampling_policy']!='native_v1'):
            raise ValueError('explicit_desktop_sampling_policy_required')
        from .core_scheduling import validate as validate_owner_smt
        validate_owner_smt(raw)
        if ('neck_preflight_policy'in raw and raw['neck_preflight_policy']!='qualified_static_neck_artifact_v1'):
            raise ValueError('explicit_neck_preflight_policy_required')
        if ('startup_integrity_policy'in raw and raw['startup_integrity_policy']!='full_byte_scan_before_admission_v1'):
            raise ValueError('explicit_startup_integrity_policy_required')
        if ('planner_archive_policy'in raw and raw['planner_archive_policy']!='segmented_exact_plans_disk_ledger_v1'):
            raise ValueError('explicit_planner_archive_policy_required')
        if 'operator_audit_retention_policy'in raw and raw['operator_audit_retention_policy']!='streamed-original-journals-v1':
            raise ValueError('explicit_original_journal_retention_required')
        if ('physics_observation_pipeline'in raw and
                raw['physics_observation_pipeline']!='post_observation_position_velocity_reuse_v1'):
            raise ValueError('explicit_physics_observation_pipeline_required')
        if ('owner_ipc_policy'in raw and raw['owner_ipc_policy']!='shared_frames_without_owner_feeders_v1'):
            raise ValueError('explicit_owner_ipc_policy_required')
        if ('operator_journal_ring_capacity'in raw and (type(raw['operator_journal_ring_capacity'])is not int
                or raw['operator_journal_ring_capacity']!=256 or raw.get('operator_audit_retention_policy')!='streamed-original-journals-v1')):
            raise ValueError('explicit_qualified_journal_capacity_required')
        if ('operator_control_lane_policy'in raw and raw['operator_control_lane_policy']!='xr90_burst64_v1'):
            raise ValueError('explicit_control_lane_policy_required')
        if raw.get("schema") != "teleop-v2-simulation-profile-v1" or raw.get("plant") != "mujoco-only":
            raise ValueError("Unsupported simulation profile")
        capabilities = raw.get("enabled_capabilities")
        if (type(capabilities) is not list or len(capabilities) not in(2,3)
                or any(type(value) is not str for value in capabilities)
                or set(capabilities) not in ({"left_arm", "right_arm"},{"left_arm", "right_arm","neck_following"})
                or len(set(capabilities))!=len(capabilities)):
            raise ValueError("This profile requires exactly the supported left and right arm capabilities")
        if ('neck_following'in capabilities)!=(raw.get('neck_following')is not None):
            raise ValueError('explicit_neck_capability_and_profile_required')
        if ('arm_spatial_partition_policy'in raw and
                (raw['arm_spatial_partition_policy']!='factorized_pair_cartesian_v1' or 'neck_following'not in capabilities)):
            raise ValueError('explicit_qualified_neck_spatial_partition_required')
        if 'neck_following'in capabilities:
            from .neck_geometry import NeckPolicy
            NeckPolicy.from_profile(cls(raw))
        names = [j["name"] for j in raw["joints"]]
        expected = [p + s for s in ("L", "R") for p in ("Sp", "Sr", "Sw", "Ep", "Ww", "Wr", "Wp")]
        if names != expected:
            raise ValueError("Named joint order mismatch")
        for j in raw["joints"]:
            for field in ("lower_rad", "upper_rad", "velocity_rad_s", "acceleration_rad_s2", "jerk_rad_s3", "effort_nm"):
                if isinstance(j[field], bool) or not math.isfinite(j[field]):
                    raise ValueError("Nonfinite joint profile")
            if j["upper_rad"] - j["lower_rad"] <= 2 * raw["joint_reserve_rad"]:
                raise ValueError("Infeasible joint reserve")
            if min(j[k] for k in ("velocity_rad_s", "acceleration_rad_s2", "jerk_rad_s3", "effort_nm")) <= 0:
                raise ValueError("Motion limits must be finite positive")
        for key, value in raw.items():
            if (isinstance(value, (int, float)) and (isinstance(value, bool) or not math.isfinite(value) or value <= 0)
                    and not (key=='operator_state_heartbeat_ns' and type(value)is int and value==0)):
                raise ValueError("Invalid finite profile field: " + key)
        if raw["joint_reserve_rad"] < math.pi / 180 - 1e-12:
            raise ValueError("One degree reserve required")
        from .domain import (INFLIGHT_POLICIES,CORRELATED_INFLIGHT_POLICIES,
            OWNER40_INFLIGHT_POLICY,OWNER40_INFLIGHT_REVISION)
        policy = raw.get("candidate_admission_policy", "strict_latest")
        if policy not in ("strict_latest", *INFLIGHT_POLICIES):
            raise ValueError("Unknown candidate admission policy")
        if policy == OWNER40_INFLIGHT_POLICY and (raw['executor_period_s'] != .04 or
                raw.get('candidate_admission_approval_sha256') != OWNER40_INFLIGHT_REVISION):
            raise ValueError('The80ms submitted-arm policy requires its explicit40ms-owner revision')
        if policy in CORRELATED_INFLIGHT_POLICIES:
            rate=raw.get('source_clock_rate_bound_ppm')
            if (type(rate) is not int or not 0<rate<=10000 or
                    raw.get('source_clock_correlation_approval_sha256') !=
                    '60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef'):
                raise ValueError('Correlated source lag requires explicit clock bound and authorization')
        elif 'source_clock_rate_bound_ppm' in raw:
            raise ValueError('Clock correlation requires its separate policy')
        from .source_history import RELATIVE_CLOCK_POLICY
        history_clock=raw.get('source_history_clock_policy')
        if 'operator_pose_history_policy' in raw and (
                raw['operator_pose_history_policy']!='original_browser_intent_window_v1' or
                history_clock!=RELATIVE_CLOCK_POLICY):
            raise ValueError('Browser original window requires its explicit original-clock profile')
        if 'operator_pending_body_bytes' in raw and (
                type(raw['operator_pending_body_bytes']) is not int or raw['operator_pending_body_bytes']!=131072 or
                raw.get('operator_ordinary_transport_policy')!='ordered-websocket-v1' or
                raw.get('operator_frame_transport_policy')!='latest-packet-push-v1'):
            raise ValueError('Pending body budget requires its explicit cloud stream profile')
        if 'operator_intent_wire_policy' in raw and (
                raw['operator_intent_wire_policy']!='compact_original_history_v1' or
                raw.get('operator_pose_history_policy')!='original_browser_intent_window_v1' or
                raw.get('operator_ordinary_transport_policy')!='ordered-websocket-v1' or
                raw.get('operator_frame_transport_policy')!='latest-packet-push-v1'):
            raise ValueError('Compact intent wire requires its explicit cloud original-window profile')
        if 'operator_numerical_history_policy' in raw and (
                raw['operator_numerical_history_policy']!='acquired_grab_pose_samples_v2' or
                raw.get('operator_pose_history_policy')!='original_browser_intent_window_v1'):
            raise ValueError('Acquired numerical samples require the explicit original browser window')
        if history_clock is not None and (history_clock!=RELATIVE_CLOCK_POLICY or
                policy not in CORRELATED_INFLIGHT_POLICIES or
                raw.get('source_history_clock_approval_sha256') !=
                '60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef'):
            raise ValueError('Original-clock rate fitting requires its explicit profile and authorization')
        approved_30ms = (raw["executor_period_s"] == .03 and
            raw.get("owner_period_approval_sha256") ==
            "3638389e39567a41ab8845adcef13e5ee505025e6a20942326458f22e08449c6")
        if raw["executor_period_s"] == .03 and not approved_30ms:
            raise ValueError("The 30 ms owner profile requires its explicit approval")
        from .timing_policy import REVISION_40
        approved_40ms=(raw['executor_period_s']==.04 and
            raw.get('owner_period_revision')=='2026-10-20-user-delegated-40ms'and
            raw.get('owner_period_approval_sha256')==REVISION_40)
        if raw['executor_period_s']==.04 and not approved_40ms:
            raise ValueError('The 40 ms owner profile requires its explicit revision')
        from .timing_policy import timing_limits
        timing_limits(raw)
        if raw.get('brake_enclosure_policy','absolute_cartesian_v1') not in (
                'absolute_cartesian_v1','absolute_then_signed_cartesian_v2'):
            raise ValueError('Unknown complete Cartesian brake enclosure policy')
        if raw.get('reference_horizon_policy','commit_wall_deadline_v1') not in (
                'commit_wall_deadline_v1','source_and_simulation_budget_v2'):
            raise ValueError('Unknown reference authority horizon policy')
        from .domain import FORECAST_BRAKE_POLICY
        if raw.get('reference_transition_policy','invalidate_all_brakes_v1') not in (
                'invalidate_all_brakes_v1',FORECAST_BRAKE_POLICY):
            raise ValueError('Unknown explicit reference transition policy')
        if raw.get('reference_transition_policy') == FORECAST_BRAKE_POLICY and (
                raw.get('reference_horizon_policy') != 'source_and_simulation_budget_v2' or
                raw.get('candidate_commit_phase') != 'end_of_submission_cycle_v1' or
                policy not in INFLIGHT_POLICIES):
            raise ValueError('Forecast reference transition requires the finite budget and owned end-cycle context')
        if 'operator_state_heartbeat_ns' in raw and (type(raw['operator_state_heartbeat_ns']) is not int or
                not 0 <= raw['operator_state_heartbeat_ns'] <= 50_000_000):
            raise ValueError('Operator state heartbeat must be an explicit integer no greater than 50 ms')
        if ('operator_presentation_publication_policy'in raw and
                raw['operator_presentation_publication_policy'] not in ('changed_frame_immediate_v2','latest_presented_with_genuine_input_v1')):
            raise ValueError('explicit_presentation_publication_policy_required')
        if raw.get('operator_selection_policy','measured_ray_v1') not in ('measured_ray_v1','direct_proximity_v1'):
            raise ValueError('Unknown operator selection policy')
        from .camera_mount import mount_for_profile
        mount_for_profile(cls(raw))
        from .rate_policy import policy_for_profile
        policy_for_profile(cls(raw))
        if raw.get('arm_servo_feedforward','bias_velocity_v1') not in ('bias_velocity_v1','inertia_passive_velocity_v1'):
            raise ValueError('unknown_arm_servo_feedforward')
        held=raw.get('held_joint_error_bounds',{})
        if type(held)is not dict or len(held)>32:raise ValueError('bounded_named_held_joint_uncertainty')
        for name,bound in held.items():
            if (type(name)is not str or not name or type(bound)is not dict or set(bound)!={'unit','max_delta'}or
                bound['unit']not in ('metres','radians')or type(bound['max_delta'])not in(int,float)or
                not math.isfinite(bound['max_delta'])or not 0<bound['max_delta']<=.1):
                raise ValueError('typed_held_joint_uncertainty_required')
        if raw.get('physical_state_continuity_policy','strict_generation_v1') not in (
                'strict_generation_v1','same_grab_edge_v2'):
            raise ValueError('Unknown physical state continuity policy')
        if 'operator_attachment_m' in raw and (type(raw['operator_attachment_m']) is not list or
                len(raw['operator_attachment_m']) != 3 or any(type(x) not in (int,float) or not math.isfinite(x)
                for x in raw['operator_attachment_m'])):
            raise ValueError('Operator attachment requires three finite metre coordinates')
        if raw.get('source_lag_retry_policy','alternate_v1') not in (
                'alternate_v1','one_fresh_if_peer_covered_v1'):
            raise ValueError('Unknown bounded fresh source retry policy')
        if raw.get('source_lag_retry_policy') == 'one_fresh_if_peer_covered_v1' and (
                raw.get('reference_horizon_policy') != 'source_and_simulation_budget_v2' or
                raw.get('candidate_commit_phase') != 'end_of_submission_cycle_v1'):
            raise ValueError('Fresh source retry requires explicit progress budgets and end-cycle admission')
        if raw.get('candidate_commit_phase','next_cycle_v1') not in (
                'next_cycle_v1','end_of_submission_cycle_v1'):
            raise ValueError('Unknown explicit candidate commit phase')
        if 'candidate_commit_offset_s' in raw and (
                raw.get('candidate_commit_phase') != 'end_of_submission_cycle_v1' or
                type(raw['candidate_commit_offset_s']) not in (int,float) or
                not 0 < raw['candidate_commit_offset_s'] < raw['executor_period_s']):
            raise ValueError('Candidate commit offset requires a finite end-cycle slot inside the owner period')
        if policy in INFLIGHT_POLICIES and raw["executor_period_s"] != .02 and not(approved_30ms or approved_40ms):
            raise ValueError("Bounded in-flight approval requires the 20 ms or approved 30 ms profile")
        if (raw["max_pursuit_s"], raw["max_feedback_age_s"], raw["max_video_age_s"]) != (.2, .25, .5):
            raise ValueError("Selected timing contracts changed")
        if "chassis_floor_clearance_m" in raw:
            cls(raw).chassis_floor_clearance
        for key in ("reference_jerk_fraction", "reference_acceleration_fraction", "reference_velocity_fraction"):
            fraction = raw.get(key, 1.)
            if isinstance(fraction, bool) or not isinstance(fraction, (int, float)) or not math.isfinite(fraction) or not 0 < fraction <= 1:
                raise ValueError("Reference policy must narrow the measured limit")
        for key, maximum in (("ik_position_tolerance_m", .001),
                             ("ik_rotation_tolerance_rad", math.radians(.5))):
            tolerance = raw.get(key, maximum)
            if isinstance(tolerance, bool) or not isinstance(tolerance, (int, float)) or not math.isfinite(tolerance) or not 0 < tolerance <= maximum:
                raise ValueError("IK tolerance must be finite and no wider than the original policy")
        if any(j["velocity_rad_s"] <= (j["acceleration_rad_s2"]*raw.get("reference_acceleration_fraction", 1.))**2/(2*j["jerk_rad_s3"]*raw.get("reference_jerk_fraction", 1.)) for j in raw["joints"]):
            raise ValueError("Reference policy leaves no acceleration-cancellation velocity reserve")
        if 'body_arm_offer_policy' in raw and (raw['body_arm_offer_policy']!='finite_original_lease_v1' or
                raw.get('body_ordinary_coupling_policy')!='independent_head_fair_v1' or
                raw.get('body_auxiliary_submission_policy')!='completed_boundary_head_pipeline_v1' or
                raw.get('candidate_idle_poll_policy')!='nonblocking_same_activation_v2' or
                raw.get('executor_period_s')!=.04):
            raise ValueError('finite_original_arm_lease_requires_independent_head_pipeline40ms')
        return cls(raw)

    @property
    def names(self):
        return tuple(j["name"] for j in self.raw["joints"])

    @property
    def motion_velocity(self): return self.values('velocity_rad_s')
    @property
    def tracking_error(self): return self.raw['tracking_error_rad']
    @property
    def max_brake_time(self): return self.raw['max_brake_s']
    @property
    def max_brake_travel(self): return self.raw['max_brake_travel_rad']

    def values(self, name):
        return np.array([j[name] for j in self.raw["joints"]])

    @property
    def chassis_floor_clearance(self):
        # Old profiles without the approved pair-specific field retain their
        # original general clearance; historical results are not reinterpreted.
        value = self.raw.get("chassis_floor_clearance_m", self.raw["clearance_m"])
        if type(value) not in (int, float) or not math.isfinite(value) or value < .0003:
            raise ValueError("Chassis-floor clearance must be finite and at least 0.3 mm")
        return float(value)

    @property
    def reference_jerk(self):
        return self.values("jerk_rad_s3") * self.raw.get("reference_jerk_fraction", 1.)

    @property
    def reference_acceleration(self):
        return self.values("acceleration_rad_s2") * self.raw.get("reference_acceleration_fraction", 1.)

    @property
    def reference_velocity(self):
        ceiling = self.values("velocity_rad_s")
        reserve = self.reference_acceleration**2 / (2*self.reference_jerk)
        return np.minimum(self.raw.get("reference_velocity_fraction", .5)*ceiling, ceiling-reserve)

    def for_side(self, side):
        if side not in SIDES:
            raise ValueError("Unknown arm")
        import copy
        raw = copy.deepcopy(self.raw)
        raw["joints"] = [j for j in raw["joints"] if j["side"] == side]
        if len(raw["joints"]) != 7:
            raise ValueError("Incomplete arm profile")
        return SimulationProfile(raw)

    @property
    def lower(self):
        return self.values("lower_rad") + self.raw["joint_reserve_rad"]

    @property
    def upper(self):
        return self.values("upper_rad") - self.raw["joint_reserve_rad"]


def _collision_parts(xml, profile):
    """Adapted narrow cache application from audited collision_geometry.py.

    Validate the entire profile before mutation. Original inertia is preserved;
    the original hull contacts are replaced by 594 pinned component contacts.
    """
    specs = json.loads(profile.read_text())
    if specs.get("schema") != "conservative-connected-component-hulls-v1" or specs.get("complete") is not True:
        raise ValueError("Incomplete collision profile")
    assets = xml.find("asset")
    resolved = []
    for spec in specs["meshes"]:
        body = xml.find(".//body[@name='%s']" % spec["body"])
        geom = next((g for g in body.findall("geom") if g.attrib == spec["source_geom"]), None)
        mesh = assets.find("mesh[@name='%s']" % spec["source_geom"]["mesh"])
        if geom is None or mesh is None or mesh.attrib != spec["source_asset"]:
            raise ValueError("Collision source geometry changed")
        for vertices in spec["parts"]:
            value = np.asarray(vertices)
            if value.ndim != 2 or value.shape[1] != 3 or len(value) < 4 or not np.isfinite(value).all():
                raise ValueError("Invalid convex component")
        resolved.append((spec, body, geom))
    for spec, body, geom in resolved:
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
        for index, vertices in enumerate(spec["parts"]):
            name = f"cad_collision_{spec['body']}_{index}"
            ET.SubElement(assets, "mesh", name=name, vertex=" ".join(str(x) for p in vertices for x in p))
            attrs = dict(spec["source_geom"])
            for key in ("name", "mesh", "pos", "quat", "axisangle", "euler", "xyaxes", "zaxis", "mass"):
                attrs.pop(key, None)
            attrs.update(name=name, mesh=name, pos="0 0 0", quat="1 0 0 0", density="0")
            ET.SubElement(body, "geom", **attrs)


class RobotModel:
    def __init__(self, manifest_path=None, profile=None,*,wheel_geometry_policy=None):
        from .wheel_geometry import POLICY as WHEEL_POLICY
        if wheel_geometry_policy not in(None,WHEEL_POLICY):raise ValueError('explicit_wheel_geometry_policy_required')
        self.profile = profile or SimulationProfile.load()
        manifest_path = Path(manifest_path or PROJECT / "profiles/model-manifest.json")
        self.manifest = json.loads(manifest_path.read_text())
        if self.manifest.get("schema") != "teleop-v2-model-manifest-v1":
            raise ValueError("Unknown model manifest")
        root = Path(self.manifest["model_root"])
        collision = Path(self.manifest["collision_profile"])
        required = {str(root / "scene.xml"), str(root / "original.urdf"), str(collision)}
        if not required.issubset(self.manifest["files"]):
            raise ValueError("Incomplete asset manifest")
        for name, expected in self.manifest["files"].items():
            if hashlib.sha256(Path(name).read_bytes()).hexdigest() != expected:
                raise ValueError("Asset hash mismatch: " + name)
        xml = ET.parse(root / "scene.xml").getroot()
        for mesh in xml.findall("./asset/mesh"):
            if str(root / "meshes" / mesh.get("file")) not in self.manifest["files"]:
                raise ValueError("Mesh absent from model manifest")
        xml.find("compiler").set("meshdir", str(root / "meshes"))
        _collision_parts(xml, collision)
        self.wheel_geometry_policy=wheel_geometry_policy;self.wheel_geometry=[]
        if wheel_geometry_policy is not None:
            from .wheel_geometry import adapt
            self.wheel_geometry=adapt(xml,root,self.manifest)
        self.xml = ET.tostring(xml, encoding="unicode")
        self.identity = hashlib.sha256((self.xml + json.dumps(self.profile.raw, sort_keys=True)).encode()).hexdigest()
        if self.wheel_geometry:
            self.identity=hashlib.sha256((self.identity+json.dumps(dict(policy=wheel_geometry_policy,
                wheels=self.wheel_geometry),sort_keys=True)).encode()).hexdigest()
        from .model_compilation import compile_model
        self.mj = compile_model(self.xml)
        if self.wheel_geometry:
            from .wheel_geometry import masks
            self.collision_contype,self.collision_conaffinity,self.wheel_guard_replacements=masks(self.mj,self.wheel_geometry)
        self.flat_floor_invariance=self.profile.raw.get('scene_root_policy')=='flat_floor_se2_invariance_v1'
        if self.profile.raw.get('scene_root_policy')not in(None,'flat_floor_se2_invariance_v1'):
            raise ValueError('explicit_scene_root_policy_required')
        if self.flat_floor_invariance:
            if self.profile.raw.get('scene_root_policy_approval_sha256')!='60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef':raise ValueError('explicit_scene_root_invariance_authorization')
            self.prove_flat_floor_invariance()
        self.pin = pin.buildModelFromUrdf(str(root / "original.urdf"))
        self.arm_jids = np.array([self.mj.joint(n).id for n in self.profile.names])
        self.qpos_ids = self.mj.jnt_qposadr[self.arm_jids].copy()
        self.dof_ids = self.mj.jnt_dofadr[self.arm_jids].copy()
        self.actuator_ids = np.array([self.mj.actuator(n + "_position").id for n in self.profile.names])
        self.held_drift_bounds=np.full(self.mj.nv,self.profile.raw['scene_rotation_error_rad'])
        self.joint_geometry_error=np.full(self.mj.njnt,self.profile.raw['scene_rotation_error_rad'])
        for jid in range(self.mj.njnt):
            if self.mj.jnt_type[jid]==mujoco.mjtJoint.mjJNT_SLIDE:
                bound=self.profile.raw['scene_translation_error_m']
                self.held_drift_bounds[self.mj.jnt_dofadr[jid]]=bound
                self.joint_geometry_error[jid]=bound
        for name,bound in self.profile.raw.get('held_joint_error_bounds',{}).items():
            jid=mujoco.mj_name2id(self.mj,mujoco.mjtObj.mjOBJ_JOINT,name)
            if jid<0 or jid in self.arm_jids or name in ('NwC','NpC'):raise ValueError('held_joint_uncertainty_scope')
            kind=self.mj.jnt_type[jid];unit='metres'if kind==mujoco.mjtJoint.mjJNT_SLIDE else 'radians'if kind==mujoco.mjtJoint.mjJNT_HINGE else None
            if unit!=bound['unit']:raise ValueError('held_joint_uncertainty_unit')
            self.held_drift_bounds[self.mj.jnt_dofadr[jid]]=bound['max_delta'];self.joint_geometry_error[jid]=bound['max_delta']
        if not np.allclose(self.mj.jnt_range[self.arm_jids], np.c_[self.profile.values("lower_rad"), self.profile.values("upper_rad")], atol=1e-12, rtol=0):
            raise ValueError("Profile limits differ from source model")
        if not np.array_equal(self.profile.values("effort_nm"), self.mj.actuator_forcerange[self.actuator_ids, 1]):
            raise ValueError("Profile effort must match unchanged source actuator cap")
        if self.mj.opt.timestep != self.profile.raw["physics_period_s"]:
            raise ValueError("Physics period mismatch")
        self.pin_joints = []
        for jid in range(1, self.pin.njoints):
            joint = self.pin.joints[jid]
            if joint.nv != 1 or joint.nq not in (1, 2):
                raise ValueError("Unsupported scalar model joint")
            self.pin_joints.append((joint, int(self.mj.joint(self.pin.names[jid]).qposadr[0])))
        self.pin_qids = np.array([self.pin.joints[self.pin.getJointId(n)].idx_q for n in self.profile.names])
        self.pin_vids = np.array([self.pin.joints[self.pin.getJointId(n)].idx_v for n in self.profile.names])
        self.frames = {}
        for side in SIDES:
            site = self.mj.site("hand_" + side + "_tcp")
            body_name = self.mj.body(int(site.bodyid[0])).name
            parent = self.pin.getFrameId(body_name)
            body = self.pin.frames[parent]
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, site.quat)
            offset = pin.SE3(rotation.reshape(3, 3), site.pos)
            self.frames[side] = self.pin.addFrame(pin.Frame("v2_" + side + "_tcp", body.parentJoint, parent, body.placement * offset, pin.FrameType.OP_FRAME))

    def prove_flat_floor_invariance(self):
        """Only an infinite horizontal world plane plus one free-root robot.

        A common world translation along this plane and world yaw preserve all
        collision distances. New obstacles or a tilted plane reject this policy.
        """
        m=self.mj;root=m.joint('root').id;body=int(m.jnt_bodyid[root]);floor=m.geom('floor').id
        if m.jnt_type[root]!=mujoco.mjtJoint.mjJNT_FREE or m.jnt_qposadr[root]!=0 or m.jnt_dofadr[root]!=0:
            raise ValueError('flat_floor_requires_exact_free_root')
        rotation=np.empty(9);mujoco.mju_quat2Mat(rotation,m.geom_quat[floor])
        if m.geom_type[floor]!=mujoco.mjtGeom.mjGEOM_PLANE or m.geom_bodyid[floor]!=0 or not np.allclose(rotation.reshape(3,3)[:,2],[0,0,1],atol=1e-12,rtol=0):
            raise ValueError('flat_floor_requires_horizontal_world_plane')
        for geom in range(m.ngeom):
            if not(m.geom_contype[geom]or m.geom_conaffinity[geom])or geom==floor:continue
            parent=int(m.geom_bodyid[geom])
            while parent and parent!=body:parent=int(m.body_parentid[parent])
            if parent!=body:raise ValueError('flat_floor_policy_excludes_other_world_geometry')

    def root_scene_drift_valid(self,origin,qpos,delta):
        p=self.profile.raw
        if not self.flat_floor_invariance:
            return bool(np.linalg.norm(delta[:3])<=p['scene_translation_error_m']and np.linalg.norm(delta[3:6])<=p['scene_rotation_error_rad'])
        def normal(q):
            w,x,y,z=map(float,q[3:7]);norm=w*w+x*x+y*y+z*z
            if not math.isfinite(norm)or abs(norm-1)>1e-8:return None
            return 2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)
        a,b=normal(origin),normal(qpos)
        if a is None or b is None:return False
        cross=(a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
        tilt=math.atan2(math.hypot(*cross),sum(x*y for x,y in zip(a,b)))
        return abs(float(qpos[2]-origin[2]))<=p['scene_translation_error_m']and tilt<=p['scene_rotation_error_rad']

    def configuration(self, qpos):
        qpos = finite_vector(qpos, self.mj.nq, "MuJoCo configuration")
        result = pin.neutral(self.pin)
        for joint, index in self.pin_joints:
            angle = qpos[index]
            result[joint.idx_q:joint.idx_q + joint.nq] = [angle] if joint.nq == 1 else [math.cos(angle), math.sin(angle)]
        return result

    def wrist_poses(self, qpos):
        data = self.pin.createData()
        pin.forwardKinematics(self.pin, data, self.configuration(qpos))
        pin.updateFramePlacements(self.pin, data)
        # Named output is in the URDF base frame, not world or camera frame.
        return {s: data.oMf[fid].copy() for s, fid in self.frames.items()}


@dataclass(frozen=True)
class IKResult:
    converged: bool
    positions: np.ndarray | None
    iterations: int
    errors: dict
    reason: str
    elapsed_ns: int


class ArmIK:
    """One instance per planner worker. No shared mutable Pinocchio Data."""
    def __init__(self, model, *, position_validator=None, posture_preference=False):
        if type(posture_preference) is not bool:
            raise ValueError("explicit_ik_posture_preference")
        self.posture_preference = posture_preference
        self.model = model
        self.position_validator = position_validator
        self.data = model.pin.createData()
        self.position_tolerance = model.profile.raw.get("ik_position_tolerance_m", .001)
        self.rotation_tolerance = model.profile.raw.get("ik_rotation_tolerance_rad", math.radians(.5))

    def solve(self, qpos, goals, active_sides=SIDES, deadline_ns=None, *, position_only=False):
        """Prefer the SDK elbow branch and optionally check modeled endpoints.

        Seeds are worker-private guesses, never reference or plant writes.
        Reached arms stay unchanged. Optional modeled endpoint checks may try
        two shoulder-swivel seeds. A selected shoulder preference acts only in the
        Jacobian nullspace; no path or braking clearance is established.
        """
        from dataclasses import replace
        started = time.monotonic_ns()
        def finish(result):
            if self.position_validator is not None and result.converged:
                result = self._clear_endpoint(qpos, goals, active, result, deadline_ns,
                                              **({'position_only': True} if position_only else {}))
            finished = time.monotonic_ns()
            if result.converged and deadline_ns is not None and finished >= deadline_ns:
                return IKResult(False, None, result.iterations, result.errors,
                                "deadline", finished - started)
            return replace(result, elapsed_ns=finished - started)
        active = tuple(active_sides)
        options = {'position_only': True} if position_only else {}
        current = self._solve(qpos, goals, active, deadline_ns, **options)
        if (current.reason not in ("converged", "unreachable_or_iteration_limit") or
                current.converged and current.iterations == 0):
            return finish(current)
        bend = {side: (3 if side == "left" else 10, -1 if side == "left" else 1) for side in active}
        score = lambda result: sum(sign * result.positions[index] > 0 for index, sign in bend.values())
        if current.converged and score(current) == len(active):
            return finish(current)
        if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
            return finish(current)
        seed = np.asarray(qpos, dtype=float).copy()
        initial = self.model.wrist_poses(qpos)
        for side, (index, sign) in bend.items():
            if current.converged and sign * current.positions[index] > 0:
                continue
            residual = pin.log6(initial[side].actInv(goals[side])).vector
            if (np.linalg.norm(initial[side].translation - goals[side].translation) < self.position_tolerance and
                    (position_only or np.linalg.norm(residual[3:]) < self.rotation_tolerance)):
                continue  # A reached member of a bilateral job is never reseeded.
            joint = "EpL" if side == "left" else "EpR"
            seed[int(self.model.mj.joint(joint).qposadr[0])] = np.clip(
                sign * .35, self.model.profile.lower[index], self.model.profile.upper[index])
            if self.posture_preference and not current.converged and -sign * goals[side].translation[1] > .4:
                # Unwind the upper arm in the existing alternate guess; executing motion stays continuous.
                seed[self.model.qpos_ids[index - 1]] = 0.
        if np.array_equal(seed, qpos):
            return finish(current)
        alternative = self._solve(seed, goals, active, deadline_ns, **options)
        selected = (alternative if alternative.converged and
                    (not current.converged or score(alternative) > score(current)) else current)
        return finish(selected)

    def _clear_endpoint(self, qpos, goals, active, current, deadline_ns, *, position_only=False):
        """Bounded endpoint selection; measured collision coverage remains separate."""
        def valid(result):
            if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
                raise TimeoutError
            clear = self.position_validator(qpos, result.positions)
            if type(clear) is not bool:
                raise ValueError("invalid_endpoint_collision_result")
            return clear
        try:
            if valid(current):
                return current
            if current.iterations == 0:
                return IKResult(False, None, current.iterations, current.errors,
                                "modeled_collision_target", 0)
            initial = self.model.wrist_poses(qpos)
            movable = []
            for side in active:
                residual = pin.log6(initial[side].actInv(goals[side])).vector
                if (np.linalg.norm(initial[side].translation - goals[side].translation) >= self.position_tolerance or
                        (not position_only and np.linalg.norm(residual[3:]) >= self.rotation_tolerance)):
                    movable.append(side)
            candidates = []
            for direction in (1, -1):
                seed = np.asarray(qpos, dtype=float).copy()
                for side in movable:
                    index = 2 if side == "left" else 9
                    sign = -1 if side == "left" else 1
                    qid = self.model.qpos_ids[index]
                    seed[qid] = np.clip(seed[qid] + direction * sign * .30,
                                        self.model.profile.lower[index], self.model.profile.upper[index])
                if np.array_equal(seed, qpos):
                    continue
                alternative = self._solve(seed, goals, active, deadline_ns,
                                          **({'position_only': True} if position_only else {}))
                if alternative.reason == "deadline":
                    raise TimeoutError
                if alternative.converged and valid(alternative):
                    candidates.append(alternative)
            if candidates:
                origin = np.asarray(qpos)[self.model.qpos_ids]
                return min(candidates, key=lambda result: float(np.linalg.norm(result.positions - origin)))
            return IKResult(False, None, current.iterations, current.errors,
                            "modeled_collision_target", 0)
        except TimeoutError:
            return IKResult(False, None, current.iterations, current.errors, "deadline", 0)
        except Exception as error:
            return IKResult(False, None, current.iterations, current.errors,
                            "modeled_collision_checker_invalid:" + type(error).__name__, 0)

    def _solve(self, qpos, goals, active_sides=SIDES, deadline_ns=None, *, position_only=False):
        started = time.monotonic_ns()
        model = self.model
        active = tuple(active_sides)
        if not active or len(set(active)) != len(active) or any(s not in SIDES for s in active):
            raise ValueError("Invalid active arms")
        if set(goals) != set(active):
            raise ValueError("One base-frame goal required per active arm")
        for goal in goals.values():
            if not np.isfinite(goal.homogeneous).all() or not np.allclose(goal.rotation.T @ goal.rotation, np.eye(3), atol=1e-8) or np.linalg.det(goal.rotation) < 0:
                raise ValueError("Invalid rigid target")
        q = model.configuration(qpos)
        if np.any(q[model.pin_qids] < model.profile.lower) or np.any(q[model.pin_qids] > model.profile.upper):
            return IKResult(False, None, 0, {}, "initial_joint_reserve", time.monotonic_ns() - started)
        errors = {}
        for iteration in range(model.profile.raw["max_solve_iterations"]):
            if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
                return IKResult(False, None, iteration, errors, "deadline", time.monotonic_ns() - started)
            pin.computeJointJacobians(model.pin, self.data, q)
            pin.updateFramePlacements(model.pin, self.data)
            reached = []
            for side in active:
                index = 0 if side == "left" else 7
                ids = slice(index, index + 7)
                current = self.data.oMf[model.frames[side]]
                relative = current.actInv(goals[side])
                error = pin.log6(relative).vector.copy()
                errors[side] = (float(np.linalg.norm(goals[side].translation - current.translation)), float(np.linalg.norm(error[3:])))
                done = errors[side][0] < self.position_tolerance and (position_only or errors[side][1] < self.rotation_tolerance)
                reached.append(done)
                if done:
                    continue  # F10: never evaluate Jlog6 for a reached arm.
                if position_only:
                    error = goals[side].translation - current.translation
                    jacobian = -pin.getFrameJacobian(model.pin, self.data, model.frames[side], pin.LOCAL_WORLD_ALIGNED)[:3, model.pin_vids[ids]]
                else:
                    jacobian = -pin.Jlog6(relative.inverse()) @ pin.getFrameJacobian(model.pin, self.data, model.frames[side], pin.LOCAL)[:, model.pin_vids[ids]]
                    error[3:] *= .3
                    jacobian[3:] *= .3
                if not np.isfinite(error).all() or not np.isfinite(jacobian).all():
                    return IKResult(False, None, iteration, errors, "nonfinite_derivative", time.monotonic_ns() - started)
                try:
                    posture_weight = (float(np.clip((goals[side].translation[0] - .25) / .15, 0., 1.) *
                        np.clip((goals[side].translation[2] - .2) / .3, 0., 1.)) if self.posture_preference else 0.)
                    if posture_weight:
                        # Fade the redundant preference near a joint boundary; keep the rigid task.
                        angles = q[model.pin_qids[ids]]
                        margin = float(np.min(np.minimum(angles - model.profile.lower[ids], model.profile.upper[ids] - angles)))
                        posture_weight *= min(1., margin / .03)
                    if posture_weight:
                        _, singular_values, basis = np.linalg.svd(jacobian, full_matrices=True)
                        singular = float(singular_values[-1])
                    else:
                        singular = float(np.linalg.svd(jacobian, compute_uv=False)[-1])
                    damping = max(.006, .03 * (1 - min(1., singular / .025)))
                    delta = -jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping ** 2 * np.eye(len(error)), error)
                    if posture_weight:
                        # Prefer mirrored forward-shoulder/swivel posture at the same rigid goal.
                        # Scaling the whole update preserves its nullspace direction.
                        null = basis[-1]
                        handedness = 1 if side == "left" else -1
                        preference = (null[0] * (handedness * .65 - q[model.pin_qids[index]]) +
                                      .1 * null[2] * (-handedness * 1.5 - q[model.pin_qids[index + 2]]))
                        posture = .30 * posture_weight * null * preference
                        posture /= max(1., float(np.max(abs(posture))) / .01)
                        delta += posture
                except np.linalg.LinAlgError:
                    return IKResult(False, None, iteration, errors, "linear_solve", time.monotonic_ns() - started)
                q[model.pin_qids[ids]] = np.clip(q[model.pin_qids[ids]] + np.clip(delta, -.15, .15), model.profile.lower[ids], model.profile.upper[ids])
            if all(reached):
                return IKResult(True, q[model.pin_qids].copy(), iteration, errors, "converged", time.monotonic_ns() - started)
        return IKResult(False, None, iteration + 1, errors, "unreachable_or_iteration_limit", time.monotonic_ns() - started)
