"""Robot-owned admission for the browser/native/MuJoCo qualification route.

Session bootstrap is explicit and disarmed. Subsequent inputs, clock proofs,
ACKs and operator feedback cross authenticated native room data lanes. This
owner never synthesizes a presentation acknowledgment or controller sample.
"""
from dataclasses import asdict,replace
from queue import Empty
import time,hashlib

from teleop_v2.actions import ActionDispatcher
from teleop_v2.operator_link import pack
from teleop_v2.transport import intent_from_owned_event,to_domain_intent
from teleop_v2.ingress_history import qualified_history
from teleop_v2.body_runtime_protocol import is_body_runtime
from measured_selection import MeasuredSelection,DirectMeasuredSelection
from owner_heap import FrozenHistory

def _timing_stamp(wall_ns=None):
    try:return (time.monotonic_ns() if wall_ns is None else wall_ns,time.thread_time_ns(),time.process_time_ns())
    except Exception:return None


def _timing_phase(start,end):
    if start is None or end is None or any(b<a for a,b in zip(start,end)):return None
    return dict(started_ns=start[0],finished_ns=end[0],wall_ns=end[0]-start[0],
        thread_cpu_ns=end[1]-start[1],process_cpu_ns=end[2]-start[2])


class BrowserActions:
    def __init__(self,runtime,route):
        self.runtime,self.route=runtime,route
        self._body_owner=is_body_runtime(runtime)
        self._reset_blockers=self._body_owner and getattr(runtime,'reset_blocker_feedback',False) is True
        self.closed=False
        s=runtime.supervisor
        self.bootstrap=dict(robot_id=s.robot_id,participant_id=s.owner,executor_participant_id='simulator',
            clock_epoch=s.source_clock_epoch,robot_clock_epoch='local-monotonic',
            stamp=asdict(replace(s.stamp('left'),grab_generation=0)),
            grab_generations=[s.channels[c].generation for c in ('left','right')],stop_latched=s.stop_latched,
            rotation_bx=[[0,0,-1],[-1,0,0],[0,1,0]],
            attachment=list(runtime.profile.raw.get('operator_attachment_m',[0,0,0])),translation_gain=s.translation_gain,
            state_heartbeat_ns=str(runtime.profile.raw.get('operator_state_heartbeat_ns',50_000_000)),
            feedback_schema='operator-feedback-v3'if self._reset_blockers else 'operator-feedback-v2'if self._body_owner else'operator-feedback-v1')
        if getattr(runtime,'interactive_preview',False):
            self.bootstrap['fault_restart_y'] = True
        read_recovery = runtime.profile.raw.get('operator_preview_read_recovery')
        if read_recovery is not None:
            if (read_recovery != 'original_deadlines_v1'
                    or runtime.profile.raw.get('operator_ordinary_transport_policy') is not None
                    or runtime.profile.raw.get('operator_frame_transport_policy') is not None):
                raise ValueError('explicit_polled_preview_read_recovery_required')
            self.bootstrap['preview_read_recovery'] = read_recovery
        if 'operator_stream_startup_timeout_ms' in runtime.profile.raw:
            value=runtime.profile.raw['operator_stream_startup_timeout_ms']
            if type(value)is not int or value not in(150,350):raise ValueError('explicit_startup_only_deadline')
            self.bootstrap['stream_startup_timeout_ms']=value
        if 'operator_frame_transport_policy' in runtime.profile.raw:
            if runtime.profile.raw['operator_frame_transport_policy']!='latest-packet-push-v1':raise ValueError('explicit_frame_transport_policy')
            self.bootstrap['frame_transport_policy']='latest-packet-push-v1'
        if runtime.profile.raw.get('operator_pose_history_policy')=='original_browser_intent_window_v1':
            self.bootstrap['intent_window_policy']='original_browser_intent_window_v1'
        # The original-byte wire window remains independent. Do not produce
        # numerical-only controller samples for a planner that never fits them.
        if (runtime.profile.raw.get('operator_numerical_history_policy')=='acquired_grab_pose_samples_v2'
                and(not self._body_owner or runtime.configuration.arm_control_policy=='resolved_rate_v1')):
            self.bootstrap['numerical_history_policy']='acquired_grab_pose_samples_v2'
        if "operator_image_detail"in runtime.profile.raw:
            from teleop_v2.image_detail import selected_plan
            self.bootstrap["image_detail"]=selected_plan(runtime.profile.raw)
        direct=runtime.profile.raw.get('operator_selection_policy')=='direct_proximity_v1'
        if direct:self.bootstrap['selection_policy']='direct_proximity_v1'
        if 'operator_streaming_policy'in runtime.profile.raw:
            if runtime.profile.raw['operator_streaming_policy']!='acquired_input_frame_witness_v1':raise ValueError('explicit_streaming_input_policy_required')
            self.bootstrap['input_authority_policy']='acquired_input_frame_witness_v1'
        if 'operator_state_witness_policy'in runtime.profile.raw:
            if runtime.profile.raw['operator_state_witness_policy']!='pose_true_edge_generations_v2':raise ValueError('explicit_pose_state_witness_policy_required')
            self.bootstrap['state_witness_policy']=runtime.profile.raw['operator_state_witness_policy']
        if 'operator_presentation_publication_policy'in runtime.profile.raw:
            self.bootstrap['presentation_publication_policy']=runtime.profile.raw['operator_presentation_publication_policy']
        if 'operator_frame_poll_policy'in runtime.profile.raw:
            if runtime.profile.raw['operator_frame_poll_policy']not in ('distinct_packet_no_idle_v1','distinct_frame_long_poll40_v1','distinct_frame_long_poll40_idle_cycle16_v1','distinct_frame_long_poll40_lookahead1_v1'):raise ValueError('explicit_frame_poll_policy_required')
            self.bootstrap['frame_poll_policy']=runtime.profile.raw['operator_frame_poll_policy']
        if 'operator_media_codec'in runtime.profile.raw:
            if runtime.profile.raw['operator_media_codec']!='annexb_intra_h264_16m_v1':raise ValueError('explicit_media_codec_required')
            self.bootstrap['media_codec']='annexb_intra_h264_16m_v1'
        if 'operator_avc_upload_policy'in runtime.profile.raw:
            policy=runtime.profile.raw['operator_avc_upload_policy']
            if policy not in('direct_video_frame_v1','owned_rgba_v1')or self.bootstrap.get('media_codec')!='annexb_intra_h264_16m_v1':
                raise ValueError('explicit_avc_upload_policy_required')
            self.bootstrap['avc_upload_policy']=policy
        if 'operator_desktop_sampling_policy'in runtime.profile.raw:
            if runtime.profile.raw['operator_desktop_sampling_policy']!='native_v1':raise ValueError('explicit_desktop_sampling_policy_required')
            self.bootstrap['desktop_sampling_policy']='native_v1'
        if 'operator_png_policy'in runtime.profile.raw:
            if runtime.profile.raw['operator_png_policy']!='unfiltered_v1':raise ValueError('explicit_png_encoding_policy_required')
            self.bootstrap['rgb_encoding_policy']='unfiltered_v1'
        if 'operator_browser_decode_policy'in runtime.profile.raw:
            if runtime.profile.raw['operator_browser_decode_policy']!='off_main_rgba_v1':raise ValueError('explicit_browser_decode_policy_required')
            self.bootstrap['rgb_decoder_policy']='off_main_rgba_v1'
        if getattr(runtime,'neck',None)is not None:self.bootstrap['neck_following']=True
        if 'operator_ack_return_policy'in runtime.profile.raw:
            if (runtime.profile.raw['operator_ack_return_policy']!='ordered-stream-receipts-v1' or
                    runtime.profile.raw.get('operator_ordinary_transport_policy')!='ordered-websocket-v1'):
                raise ValueError('explicit_stream_ack_return_policy_required')
            self.bootstrap['ack_return_policy']='ordered-stream-receipts-v1'
        if 'operator_ordinary_transport_policy'in runtime.profile.raw:
            if runtime.profile.raw['operator_ordinary_transport_policy']!='ordered-websocket-v1':raise ValueError('explicit_ordinary_transport_policy_required')
            self.bootstrap['ordinary_transport_policy']='ordered-websocket-v1'
        if 'operator_pending_body_bytes' in runtime.profile.raw:
            budget=runtime.profile.raw['operator_pending_body_bytes']
            if (type(budget) is not int or budget!=131072 or
                    runtime.profile.raw.get('operator_ordinary_transport_policy')!='ordered-websocket-v1' or
                    runtime.profile.raw.get('operator_frame_transport_policy')!='latest-packet-push-v1'):
                raise ValueError('explicit_cloud_pending_body_budget')
            self.bootstrap['pending_body_bytes']=budget
        if 'operator_intent_wire_policy' in runtime.profile.raw:
            if (runtime.profile.raw['operator_intent_wire_policy']!='compact_original_history_v1' or
                    self.bootstrap.get('intent_window_policy')!='original_browser_intent_window_v1' or
                    runtime.profile.raw.get('operator_ordinary_transport_policy')!='ordered-websocket-v1' or
                    runtime.profile.raw.get('operator_frame_transport_policy')!='latest-packet-push-v1'):
                raise ValueError('explicit_cloud_compact_intent_wire_policy')
            self.bootstrap['intent_wire_policy']='compact_original_history_v1'
        if self._body_owner:
            self.bootstrap.update(requires_enable=True,body_controls=runtime.configuration.controls.binding,neck_following=True)
            if getattr(runtime,'network_browser_resume',False):self.bootstrap['browser_resume']=True
            if getattr(runtime,'gripper_control',None):
                self.bootstrap['gripper_control']=runtime.gripper_control
                self.bootstrap['wrist_position_policy']='registered-stereo-v1'
            if getattr(runtime,'collision_recovery_policy',None) in ('held_y_simulation_v1','held_y_grab_simulation_v2'):
                self.bootstrap['collision_recovery_policy']=runtime.collision_recovery_policy
            if runtime.configuration.controls.binding in ('direct-stick-r3-robot-relative-v1','direct-stick-robot-relative-v1'):
                self.bootstrap['view_placement_policy']='gravity-centered-capture-v1'
        profile=getattr(runtime,'latency_profile',None)
        if profile is not None and profile.name!='local-v1':
            if not self._body_owner or profile.name not in ('wan-mujoco-v1','wan-mujoco-v2') or s.latency_profile!=profile:
                raise ValueError('explicit_matching_mujoco_latency_profile_required')
            self.bootstrap.update(latency_profile=profile.name,stream_startup_timeout_ms=profile.startup_ms,state_heartbeat_ns="50000000")
        self.selection=(DirectMeasuredSelection if direct else MeasuredSelection)(runtime,route.render.profile.identity)
        self.dispatcher=runtime.dispatcher(self.selection)if self._body_owner else ActionDispatcher(s,select=self.selection,physical_continuity_policy=
            runtime.profile.raw.get('physical_state_continuity_policy','strict_generation_v1'),
            state_witness_policy=runtime.profile.raw.get('operator_state_witness_policy'),
            head_handler=None if getattr(runtime,'neck',None)is None else runtime.neck.accept)
        if runtime.profile.raw.get('initial_alignment_policy') is not None:
            if s.initial_alignment_policy!=runtime.profile.raw['initial_alignment_policy']:
                raise ValueError('initial_alignment_owner_bootstrap_policy_mismatch')
            self.bootstrap['initial_alignment_policy']=s.initial_alignment_policy
        self.proof=None
        self._clock_failed=False
        self.rows=FrozenHistory(max_records=40000,max_record_bytes=8192,max_total_bytes=67_108_864,name='browser-actions')
        self.counts=dict(actions=0,acks=0,ack_offer_losses=0,intents=0,intents_admitted=0,
                         invalid_history=0,unqualified_clock=0,clock_proofs=0,clock_conflicts=0,empty_ingress_polls=0)

    def poll_clock(self):
        """Refresh one original clock receipt; no input handoff or expiry pass.

        Empty before-physics reads use this bounded check. The sole owner's
        immediately following _enforce still runs original expiry once.
        """
        if self.closed:return False
        s=self.runtime.supervisor;transport=self.route.transport
        try:
            receipt=transport.take_browser_clock_receipt()
            try:
                if self._clock_failed:raise ValueError('clock_owner_requires_new_session')
                self.proof=receipt.proof.refine(self.proof)
                self.counts['clock_proofs']+=1
                self.rows.append(dict(kind='clock_proof',received_ns=time.monotonic_ns(),exchange=asdict(receipt),proof=asdict(self.proof),
                    **({'control_provenance':transport.control_provenance}if getattr(transport,'control_provenance',None)is not None else{})))
            except ValueError as error:
                self.proof=None;self._clock_failed=True;self.counts['clock_conflicts']+=1
                self.rows.append(dict(kind='clock_rejected',received_ns=time.monotonic_ns(),exchange=asdict(receipt),reason=str(error)))
        except Empty:pass
        now=time.monotonic_ns()
        valid=self.proof is not None and self.proof.established_ns<=now<=self.proof.expires_ns
        if valid and s.source_clock_rate_bound_ppm is not None:
            valid=self.proof.drift_ppm<=s.source_clock_rate_bound_ppm
        s.set_health(now,clock_valid=valid)
        return valid

    def pump(self,packets):
        if self.closed:return
        s=self.runtime.supervisor;transport=self.route.transport
        valid=self.poll_clock()
        complete_poses=getattr(self.dispatcher,'handoff_witness_policy',None)=='overlapping_original_true_edges_v1'
        events=self.route.take_control_events()
        if not events and type(packets)is list and not packets:
            # No handoff exists to admit or archive. poll_clock above still
            # checks original health; the sole owner's following final fence
            # expires physical leases before any actuator interval.
            self.counts['empty_ingress_polls']=self.counts.get('empty_ingress_polls',0)+1
            return
        batch_started=time.monotonic_ns();timing_start=_timing_stamp(batch_started)
        with self.dispatcher.ingress_batch(time.monotonic_ns):
            actions_start=_timing_stamp()
            for event in events:
                if event['kind']!='action':raise ValueError('sole_browser_ack_reader_required')
                self.counts['actions']+=1
                if not valid:
                    self.counts['unqualified_clock']+=1
                self.route.sync_revision();received=time.monotonic_ns()
                ack=self.dispatcher.dispatch_parsed(event['parsed_action'],received,
                    authenticated_participant=event['participant_id'],proof=self.proof if valid else None,
                    owned_received_ns=event['received_ns'] if event.get('control_provenance',{}).get('policy')=='owned_native_control_v1' else None)
                ack_offered=None
                if ack is not None:
                    self.counts['acks']+=1
                    ack_offered=transport.offer_dispatch_ack(ack)
                    self.counts['ack_offer_losses']+=not ack_offered
                self.rows.append(dict(kind='action',received_ns=received,native_received_ns=event['received_ns'],
                    **({'control_provenance':event['control_provenance']}if 'control_provenance'in event else{}),
                    **({'y_hold_continuity':self.dispatcher.y_hold_continuity}if self.dispatcher.y_hold_continuity is not None else{}),
                    **({'body_health_continuity':self.dispatcher.body_health_continuity}if getattr(self.dispatcher,'body_health_continuity',None) is not None else{}),
                    raw_hex=event['data'].hex(),ack=None if ack is None else asdict(ack),ack_offered=ack_offered,
                    clock_qualified=valid))
            actions_end=_timing_stamp()
            if complete_poses:
                if type(packets)is not list or len(packets)>2:
                    raise ValueError('bounded_owned_pose_handoff2')
                self._pump_intents(packets,valid)
            poses_end=_timing_stamp()
        if self.dispatcher.ingress_policy is not None:
            finished=time.monotonic_ns();timing_end=_timing_stamp(finished)
            self.rows.append(dict(kind='ingress_batch',policy=self.dispatcher.ingress_policy,
                started_ns=batch_started,finished_ns=finished,actions=len(events),
                passive_timing=dict(schema='bounded-ingress-timing-v1',poses_in_batch=complete_poses,
                    pose_count=len(packets) if complete_poses else None,
                    batch=_timing_phase(timing_start,timing_end),enter=_timing_phase(timing_start,actions_start),
                    actions=_timing_phase(actions_start,actions_end),poses=_timing_phase(actions_end,poses_end),
                    finalize=_timing_phase(poses_end,timing_end))))

        if not complete_poses:self._pump_intents(packets,valid)

    def _pump_intents(self,packets,valid):
        s=self.runtime.supervisor
        for event in packets:
            self.counts['intents']+=1
            if not valid:
                self.counts['unqualified_clock']+=1
                self.rows.append(dict(kind='intent_rejected',reason='unqualified_clock',received_ns=time.monotonic_ns(),
                                     native_received_ns=event['received_ns'],raw_hex=event['data'].hex()))
                continue
            received=time.monotonic_ns()
            try:
                wire=intent_from_owned_event(event)
                intent=to_domain_intent(wire,self.proof,received,expected_robot_id=s.robot_id,
                    authenticated_participant=event['participant_id'])
            except ValueError:
                self.rows.append(dict(kind='intent_rejected',reason='wire_clock_or_identity',raw_hex=event['data'].hex(),received_ns=received));continue
            bound=getattr(self.dispatcher,'state_witness_policy',None)is not None or wire.state_binding is not None
            admitted=(self.dispatcher.submit_bound_intent(intent,wire.state_binding,received)if bound else s.submit_intent(intent,received))
            if admitted:
                self.counts['intents_admitted']+=1
                if not self._body_owner or self.runtime.configuration.arm_control_policy=='resolved_rate_v1':
                    history=qualified_history(event,intent,self.proof,received,s,
                        clock_rate_bound_ppm=self.runtime.history_clock_rate_bound_ppm)
                    if history is None:
                        self.counts['invalid_history']+=1;self.runtime._source_histories[intent.channel].reset()
                    else:self.runtime._source_histories[intent.channel]=history
                # Position planning never consumes a fitted numerical history.
                # Native strict parsing, newest original-clock admission and
                # complete audited wire-window originals remain unchanged.
            self.rows.append(dict(kind='intent',received_ns=received,
                **({'control_provenance':event['control_provenance']}if 'control_provenance'in event else{}),admitted=admitted,raw_hex=event['data'].hex(),
                admission_reason=s.events[-1].reason,
                state_witness_adopted=bool(bound and admitted),
                presentation_witness_adopted=admitted and s.presentation is intent.presented_frame))

    def feedback(self):
        if self.closed:return
        s=self.runtime.supervisor;observation=self.runtime.last_observation
        value=dict(schema='operator-feedback-v1',robot_id=s.robot_id,participant_id=s.owner,
            stamp=asdict(replace(s.stamp('left'),grab_generation=0)),
            grab_generations=[s.channels[c].generation for c in ('left','right')],clock_epoch='local-monotonic',
            original_ns=observation.sample_ns,label=self.runtime.status_label if self._body_owner else s.status_label,observation_sequence=self.runtime.observation_sequence,
            stationary=[s.channels[c].stationary for c in ('left','right')])
        if self._body_owner:
            # One owner snapshots its current read-only lifecycle. This own
            # original time is distinct from the linked motor observation.
            observed=time.monotonic_ns()
            value.update(schema='operator-feedback-v3' if self._reset_blockers else 'operator-feedback-v2',lifecycle=dict(
                observed_ns=observed,support_enabled=self.runtime.plant.support_enabled,
                operator_enabled=s.operator_enabled,phase=self.runtime.operations.phase,
                operation_generation=self.runtime.operations.generation,reason=self.runtime.operations.reason))
            if self._reset_blockers:value['reset_blockers']=self.dispatcher.reset_blockers(observed)
        raw=pack(value);started=time.monotonic_ns()
        offered=self.route.transport.offer_operator_feedback(raw)
        finished=time.monotonic_ns()
        # Passive evidence only. A bounded observer failure cannot change the
        # already completed feedback publication or robot authority.
        try:
            if not self.rows.append(dict(kind='feedback_stage',schema='feedback-stage-v1',stage='owner_offer',
                    started_ns=started,finished_ns=finished,packet_sha256=hashlib.sha256(raw).hexdigest(),
                    bytes=len(raw),raw_hex=raw.hex(),original_ns=value['original_ns'],
                    observation_sequence=value['observation_sequence'],
                    lifecycle_observed_ns=value.get('lifecycle',{}).get('observed_ns'),offered=offered is not False)):
                self.counts['feedback_trace_failures']=self.counts.get('feedback_trace_failures',0)+1
        except Exception:self.counts['feedback_trace_failures']=self.counts.get('feedback_trace_failures',0)+1

    def retire(self):
        """Owner-only fence. Old callbacks can no longer alter runtime health."""
        if self.closed:return
        if getattr(self,'_body_owner',False):self.runtime.retire_dispatcher(self.dispatcher)
        self.closed=True
