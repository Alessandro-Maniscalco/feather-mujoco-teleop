"""Qualification bridge: plant snapshots -> EGL -> H264 -> exact decode.

No presentation is manufactured here. The scripted operator separately records
a virtual presentation acknowledgment; actual Quest presentation is unmeasured.
"""
from collections import OrderedDict
from teleop_v2.capture_window import notice_entries, POLICY as CAPTURE_RECEIPT_POLICY
from teleop_v2.domain import FrameReference
from teleop_v2.loopback import LoopbackTransport
from teleop_v2.owned_control import ControlBinding
from teleop_v2.rendering import RenderWorker, RenderReceipt, SceneSnapshot, FRAME_HANDOFF_HASH
from teleop_v2.camera_mount import mount_for_profile
from teleop_v2.rendering import stereo_for_profile,video_bitrate_for_profile
from owner_heap import FrozenHistory
from teleop_v2.transport import intent_from_owned_event
from uuid import uuid4
import time


def action_handoff_for(runtime):
    from teleop_v2.body_runtime_protocol import is_body_runtime
    from teleop_v2.loopback import NATIVE_ACTION_FRAME_POLICY
    return NATIVE_ACTION_FRAME_POLICY if is_body_runtime(runtime) else None


def stereo_for_runtime(runtime):
    profile=stereo_for_profile(runtime.profile)
    ipd=getattr(runtime,'operator_headset_ipd',None)
    if ipd is None:return profile
    from dataclasses import replace
    return replace(profile,baseline_m=2*ipd)


class NativeRoute:
    def __init__(self, runtime, output, *, decoded_rgb=False, browser_clock_epoch=None):
        self._initialize(runtime)
        try:
            self.render = RenderWorker(runtime.model.xml, runtime.model.identity,stereo_for_runtime(runtime),camera_mount=self.camera_mount)
            options={'decoded_rgb':decoded_rgb,'video_max_bitrate':video_bitrate_for_profile(runtime.profile)}
            if self.image_detail is not None:options['image_detail']=self.image_detail
            if runtime.profile.raw.get('operator_control_lane_policy')is not None:options['control_lane_policy']=runtime.profile.raw['operator_control_lane_policy']
            if runtime.profile.raw.get('owner_ipc_policy')is not None:options['owner_ipc_policy']=runtime.profile.raw['owner_ipc_policy']
            if self.action_handoff_policy is not None:options['action_handoff_policy']=self.action_handoff_policy
            delivery=runtime.profile.raw.get('operator_control_delivery_policy')
            if delivery is not None:
                options.update(control_delivery_policy=delivery,control_binding=ControlBinding.from_runtime(runtime))
            if browser_clock_epoch is not None:options['browser_clock_epoch']=browser_clock_epoch
            if getattr(getattr(runtime,'latency_profile',None),'name','local-v1')!='local-v1':options['latency_profile_name']=runtime.latency_profile.name
            if runtime.profile.raw.get('operator_pose_history_policy')=='original_browser_intent_window_v1':
                options['intent_window']=True
            self.transport = LoopbackTransport(output,frame_source=self.render.export_frame_channel(),
                                               executor_period_ns=runtime.period_ns,**options)
        except BaseException:
            self.close()
            raise

    def _initialize(self,runtime):
        # This changes media sampling only. Original physics observations and
        # source times remain authoritative; repeated observations still skip.
        self.capture_period_ns=runtime.profile.raw.get('operator_capture_interval_ns',33_333_333)
        if type(self.capture_period_ns)is not int or self.capture_period_ns not in (30_000_000,33_333_333):
            raise ValueError('explicit_media_capture_interval_required')
        self.image_detail=None
        if 'operator_image_detail'in runtime.profile.raw:
            from teleop_v2.image_detail import selected_plan
            self.image_detail=selected_plan(runtime.profile.raw)
        if self.image_detail is not None:
            from teleop_v2.body_runtime_protocol import is_body_runtime
            if not is_body_runtime(runtime):raise ValueError("image_detail_requires_disabled_body_owner")
        self.runtime = runtime
        self.action_handoff_policy=action_handoff_for(runtime)
        self.camera_mount=mount_for_profile(runtime.profile)
        self.render = None
        self.transport = None
        self.rows = FrozenHistory(max_records=40000,max_record_bytes=32768,max_total_bytes=67_108_864,name='capture-native-route')
        self.control_events = []
        self.control_handoff_capacity=64 if runtime.profile.raw.get("operator_control_lane_policy")=="xr90_burst64_v1" else 32
        self.ready = False
        self.next_capture_ns = 0
        self.frame_id = 0
        self.last_offered_observation_ns = -1
        self.closed = False
        self.retired = False
        self.health_fault = None
        self.counts = {"authority_only_revisions": 0, "rendered": 0, "decoded": 0, "received_intents": 0,
                       "received_actions": 0, "received_acks": 0,
                       "control_event_drops": 0, "timeline_drops": 0,
                       "retired_renders": 0, "ineligible_decodes": 0, "revision_changes": 0,
                       "nonadvancing_observation_skips": 0,
                       "render_offer_drops": 0, "frame_offer_drops": 0}
        self._capture_receipts = OrderedDict()
        self._last_registered_capture_id = -1
        self.capture_epoch = None
        self.revision = None
        self.sync_revision()

    @classmethod
    def from_prepared(cls,runtime,prepared):
        from data_rebuild import PreparedData
        if(type(prepared)is not PreparedData or type(prepared.renderer)is not RenderWorker
                or type(prepared.transport)is not LoopbackTransport):
            raise ValueError('prepared_data_owners_required')
        render,transport=prepared.renderer,prepared.transport
        if(render.closed or transport.closed or render.model_hash!=runtime.model.identity
                or render.camera_mount!=mount_for_profile(runtime.profile) or render.profile.identity!=stereo_for_runtime(runtime).identity or prepared.executor_period_ns!=runtime.period_ns
                or transport.executor_period_ns!=runtime.period_ns
                or prepared.browser_clock_epoch!=runtime.supervisor.source_clock_epoch
                or getattr(transport,'latency_profile_name','local-v1')!=getattr(getattr(runtime,'latency_profile',None),'name','local-v1')
                or transport.intent_window!=(runtime.profile.raw.get('operator_pose_history_policy')=='original_browser_intent_window_v1')
                or transport.control_lane_policy!=runtime.profile.raw.get('operator_control_lane_policy')
                or getattr(transport,'control_delivery_policy',None)!=runtime.profile.raw.get('operator_control_delivery_policy')
                or runtime.profile.raw.get('operator_control_delivery_policy')is not None and
                    getattr(transport,'control_binding',None)!=ControlBinding.from_runtime(runtime)
                or transport.video_max_bitrate!=video_bitrate_for_profile(runtime.profile)
                or getattr(transport,'action_handoff_policy',None)!=action_handoff_for(runtime)
                or getattr(transport,'image_detail',None)!=runtime.profile.raw.get('operator_image_detail')
                or 'view_rgb'not in transport.channels
                or render.process.exitcode is not None or transport.process.exitcode is not None
                or transport.server.poll()is not None):
            raise ValueError('prepared_data_context_or_health')
        route=cls.__new__(cls)
        route._initialize(runtime)
        route.render,route.transport=render,transport
        return route

    def _park_authority_revision(self,revision):
        """An admitted Disable changes permission, not measured optics.

        Retain the SAME registered captures/times only across this exact one
        control revision. Session/config/model/scene/calibration changes and
        other runtimes keep the normal epoch-retirement rule.
        """
        from teleop_v2.body_runtime_protocol import is_body_runtime
        r=self.runtime
        if not is_body_runtime(r) or not r.operations.parking or r.supervisor.operator_enabled:
            return False
        operation=r.operations.operation
        if operation is None:return False
        old,current=operation.request.context,operation.admitted_context
        before=(old[0],old[3],old[4],old[5],old[6])
        after=(current[0],current[3],current[4],current[5],current[6])
        return bool(operation.request.kind=='disable'and old[:-1]==current[:-1]and
            current[-1]==old[-1]+1 and r.operations.context()==current and
            self.revision==before and revision==after)

    def sync_revision(self):
        """Call before every action dispatch as well as poll, in one owner.

        Calibration/scene changes can occur inside a received action batch.
        Retire the old registry synchronously before admitting its next item.
        """
        supervisor = self.runtime.supervisor
        revision = (supervisor.session_epoch, supervisor.config_hash, supervisor.model_hash,
                    supervisor.scene_revision, supervisor.calibration_revision)
        if revision != self.revision and self._park_authority_revision(revision):
            previous=self.revision;self.revision=revision
            self.counts['authority_only_revisions']+=1
            self.record(dict(kind='capture_park_authority_revision',capture_epoch=self.capture_epoch,
                previous_revision=previous,current_revision=revision,
                park_admitted_ns=self.runtime.operations.operation.admitted_ns,
                original_disable_source_ns=self.runtime.operations.operation.request.source_original_ns))
        if revision != self.revision:
            retired_epoch=self.capture_epoch
            retired_entries=tuple((ref.frame_id,receipt.capture.source.original,submitted)
                for ref,(receipt,submitted)in self._capture_receipts.items())
            self.capture_epoch = "native-"+uuid4().hex
            self.runtime.registry.begin_epoch(self.capture_epoch)
            self._capture_receipts.clear()
            if retired_entries:
                self.record(dict(kind='capture_epoch_retired',retired_capture_epoch=retired_epoch,
                    active_capture_epoch=self.capture_epoch,observed_ns=time.monotonic_ns(),
                    registered_originals=retired_entries))
            self._last_registered_capture_id = -1
            self.revision = revision
            self.next_capture_ns = 0
            self.counts["revision_changes"] += 1
            self.record({"kind": "capture_revision", "capture_epoch": self.capture_epoch,
                         "session_epoch": revision[0], "config_hash": revision[1], "model_hash": revision[2],
                         "scene_revision": revision[3], "calibration_revision": revision[4]})
        if supervisor.model_hash != self.runtime.model.identity:
            raise RuntimeError("native_route:model_identity_changed_requires_restart")
        return self.capture_epoch

    def _fault(self, source, reason):
        if self.health_fault is None:
            self.health_fault = {"source": str(source)[:32], "reason": str(reason)[:256],
                                 "at_ns": time.monotonic_ns()}
            self.ready = False
            self.control_events.clear()
            self.runtime.external_fault("native_route:"+self.health_fault["source"],
                                        self.health_fault["at_ns"], details=self.health_fault)
            self.record({"kind": "transport_fault", **self.health_fault})
        return [], []

    def _child_fault(self):
        for source, owner in (("transport",self.transport),("renderer",self.render)):
            process = getattr(owner,"process",None)
            if process is not None and process.exitcode is not None:
                return source, "owned_child_exited:"+str(process.exitcode)
        server = getattr(self.transport,"server",None)
        if server is not None and server.poll() is not None:
            return "transport", "owned_server_exited:"+str(server.returncode)
        heartbeat = getattr(self.transport,"heartbeat",None)
        if heartbeat is not None:
            original = heartbeat.value
            if original and time.monotonic_ns()-original >= 200_000_000:
                return "transport", "owned_native_heartbeat_expired_200ms"
        return None

    def poll(self, now_ns, *, controls_only=False, inputs_only=False, actions_only=False):
        if type(controls_only)is not bool:raise ValueError('explicit_controls_only_required')
        if type(inputs_only)is not bool or (inputs_only and controls_only):
            raise ValueError('explicit_disjoint_input_poll_required')
        if type(actions_only)is not bool or actions_only and(controls_only or inputs_only):
            raise ValueError('explicit_disjoint_actions_poll_required')
        if self.closed or getattr(self,'retired',False):return [], []
        if self.health_fault is not None:
            return [], []
        fault = self._child_fault()
        if fault is not None:
            return self._fault(*fault)
        try:
            return self._poll(now_ns,controls_only=controls_only,inputs_only=inputs_only,**(dict(actions_only=True)if actions_only else{}))
        except (RuntimeError, ValueError, OSError) as error:
            # Latch health loss without waiting for child cleanup or unwinding
            # the executor loop. Runtime.step still owns actual braking/rest.
            return self._fault("route", type(error).__name__+":"+str(error))

    def _poll(self, now_ns, *, controls_only=False, inputs_only=False, actions_only=False):
        self.sync_revision()
        if not (controls_only or inputs_only or actions_only) and now_ns >= self.next_capture_ns:
            observation = self.runtime.last_observation
            if observation.sample_ns > self.last_offered_observation_ns:
                self.frame_id += 1
                reference = FrameReference(self.capture_epoch, self.frame_id, self.render.profile.identity)
                snapshot = SceneSnapshot.from_observation(observation, reference,
                                                           plant_clock_epoch="local-monotonic",camera_mount=self.camera_mount)
                if self.image_detail is not None:
                    from dataclasses import replace
                    from teleop_v2.image_detail import witness
                    snapshot=replace(snapshot,diagnostic_motor_off=witness(self.runtime,observation))
                accepted = self.render.offer(snapshot)
                self.counts["render_offer_drops"] += not accepted
                if accepted:
                    self.last_offered_observation_ns = observation.sample_ns
            else:
                # Polling commands/ACKs can continue after physics stops or
                # stalls. The same source observation cannot become a fresh
                # capture under a new frame ID, epoch, or receipt timestamp.
                self.counts["nonadvancing_observation_skips"] += 1
            if self.next_capture_ns == 0 or now_ns-self.next_capture_ns > 100_000_000:
                self.next_capture_ns = now_ns
            self.next_capture_ns += self.capture_period_ns
        packets, decoded = [], []
        events=(self.transport.poll(actions_only=True)if actions_only else
            self.transport.poll(inputs_only=True)if inputs_only else
            self.transport.poll(controls_only=True)if controls_only else self.transport.poll())
        for event in events:
            if event["kind"] == "ready":
                self.ready = True
            elif event["kind"] == "intent":
                self.counts["received_intents"] += 1
                packets.append(event)
                wire = intent_from_owned_event(event)
                self.record({"kind": "intent_received", "channel": wire.channel, "sequence": wire.sequence,
                                  "source_ns": wire.source_time_ns, "received_ns": event["received_ns"]})
                continue
            elif event["kind"] in ("action", "ack"):
                self.counts["received_"+event["kind"]+"s"] += 1
                if len(self.control_events) < self.control_handoff_capacity:
                    self.control_events.append(event)
                else:
                    self.counts["control_event_drops"] += 1
                self.record({**{k:v for k,v in event.items() if k not in ("data", "parsed_action")},
                             "data_hex": event["data"].hex()})
                continue
            elif event["kind"] == "capture":
                receipt=event["receipt"]
                if type(receipt) is not RenderReceipt or event.get("handoff_hash")!=FRAME_HANDOFF_HASH:
                    return self._fault("transport","invalid_typed_capture_receipt")
                entries = notice_entries(event, require_window=(
                    getattr(self.transport, 'capture_receipt_policy', None) == CAPTURE_RECEIPT_POLICY))
                if receipt.capture.reference.epoch!=self.capture_epoch:
                    self.counts["retired_renders"]+=1
                    self.record({"kind":"retired_render","reference":receipt.capture.reference.__dict__,
                        "receipt":receipt,"capture_ns":receipt.capture.source.original,
                        "native_submitted_ns":event.get('submitted_ns'),"observed_ns":now_ns,
                        "active_capture_epoch":self.capture_epoch})
                    continue
                if (receipt.capture.model_hash!=self.runtime.model.identity or receipt.capture.mount_hash!=self.camera_mount or
                    receipt.capture.reference.profile_hash!=self.render.profile.identity):
                    return self._fault("transport","capture_identity_mismatch")
                # Validate the whole immutable window before registering anything.
                for prior, submitted in entries:
                    c = prior.capture
                    if (c.reference.epoch != self.capture_epoch or
                            c.model_hash != self.runtime.model.identity or c.mount_hash != self.camera_mount or
                            c.reference.profile_hash != self.render.profile.identity):
                        raise ValueError("capture_history_identity_mismatch")
                    known = self.runtime.registry.capture(c.reference)
                    if known is not None and known != c:
                        raise ValueError("capture_history_changed_original")
                    old = self._capture_receipts.get(c.reference)
                    if old is not None and old != (prior, submitted):
                        raise ValueError("capture_history_changed_receipt")
                for prior, submitted in entries:
                    c = prior.capture
                    if self.runtime.registry.capture(c.reference) is not None:
                        continue
                    if c.reference.frame_id <= self._last_registered_capture_id:
                        # An old entry outside the bounded registry cannot revive.
                        continue
                    self.runtime.registry.register(c)
                    self._last_registered_capture_id = c.reference.frame_id
                    self._capture_receipts[c.reference] = (prior, submitted)
                    while len(self._capture_receipts) > self.runtime.registry.capacity:
                        self._capture_receipts.popitem(last=False)
                    self.counts["rendered"] += 1
                    self.record({"kind":"rendered","frame_id":c.reference.frame_id,
                        "capture_ns":c.source.original,"render_started_ns":prior.render_started_ns,
                        "render_finished_ns":prior.render_finished_ns,"profile":c.reference.profile_hash,
                        "wrist_snapshot_max_error_m":prior.wrist_snapshot_max_error_m,
                        "native_submitted_ns":submitted})
                continue
            elif event["kind"] == "decoded":
                capture = self.runtime.registry.capture(event["reference"])
                if (event["reference"].epoch != self.capture_epoch or capture is None or
                        capture.source.original != event["capture_ns"]):
                    self.counts["ineligible_decodes"] += 1
                    self.record({"kind": "ineligible_decoded", "reference": event["reference"].__dict__,
                                 "capture_ns": event["capture_ns"], "decode_ns": event["decode_ns"]})
                    continue
                self.counts["decoded"] += 1
                decoded.append(event)
            elif event["kind"] == "error":
                return self._fault("transport", event["reason"])
            self.record({**event, "reference": None if "reference" not in event else event["reference"].__dict__})
        if inputs_only or actions_only:return packets,decoded
        for status in self.render.status():
            if status[0] == "error":
                return self._fault("renderer", str(status))
        return packets, decoded

    def record(self, row):
        if not self.rows.append(row):
            self.counts["timeline_drops"] += 1

    def take_control_events(self):
        rows, self.control_events = self.control_events, []
        return rows

    def close(self):
        if self.closed:
            return {"already_closed": True}
        self.closed = True
        # Stop the sole pixel consumer before its creator unlinks the slot.
        transport_receipt=self.transport.close() if self.transport else None
        return {"render": self.render.close() if self.render else None,
                "transport": transport_receipt,
                "counts": self.counts, "capture_epoch": self.capture_epoch,
                "health_fault": self.health_fault,"timeline":self.rows.receipt(),
                "frame_handoff_hash":FRAME_HANDOFF_HASH}
