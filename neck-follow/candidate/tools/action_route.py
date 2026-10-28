"""Qualification bridge for the production action and acknowledgment protocol.

Only session bootstrap is trusted out of band. Every lifecycle input thereafter
crosses the owned native transport. Scripted controller motion begins after an
accepted acquisition ACK, so a delayed ACK cannot create an attachment jump.
"""
import time

from teleop_v2.actions import ActionDispatcher, WirePresentation
from teleop_v2.domain import GenerationStamp
from measured_selection import MeasuredSelection, capture_ray
from scripted_actions import ActionBootstrap, ScriptedActions
from source_process import ProcessActions


class NativeActions:
    def __init__(self, runtime, route, proof, *, input_hz=60., source_mode="process"):
        s = runtime.supervisor
        stamp = GenerationStamp(s.session_epoch,0,s.stop_generation,s.config_hash,s.model_hash,
                                s.scene_revision,s.calibration_revision)
        bootstrap = ActionBootstrap(s.robot_id,s.owner,"simulator",s.source_clock_epoch,
                                    stamp,tuple(s.channels[c].generation for c in ("left","right")))
        self.runtime,self.route,self.proof = runtime,route,proof
        self.selection = MeasuredSelection(runtime,route.render.profile.identity)
        self.dispatcher = ActionDispatcher(s,select=self.selection)
        if source_mode not in ("process","thread"):
            raise ValueError("declared source mode required")
        self.client = (ProcessActions(bootstrap,route.transport.action_sender(),frequency_hz=input_hz,
                                     ack_receiver=route.transport.claim_client_ack_receiver())
            if source_mode == "process" else ScriptedActions(bootstrap,route.transport.offer_action,frequency_hz=input_hz))
        self.initial_calibration = stamp.calibration_revision
        self.next_calibration_ns = 0
        self.pending = {}
        self.outcomes = []
        self.ack_offer_drops = self.input_offer_drops = 0
        for side in ("left","right"):
            self.input_offer_drops += not self.client.set_state("tracking",side,True)
        for kind in ("focus","neutral"):
            self.input_offer_drops += not self.client.set_state(kind,"global",True)

    @property
    def ready(self):
        now = time.monotonic_ns()
        s = self.runtime.supervisor
        return (self.client.snapshot.stamp.calibration_revision > self.initial_calibration
            and self.client.snapshot.presentation_ready(now)
            and s._video_reason(s.presentation,now) is None)

    def present(self, shown):
        self.input_offer_drops += not self.client.set_presentation(
            WirePresentation(shown.reference,shown.presented_ns,shown.valid_until_ns))

    def pump(self, now_ns):
        for event in self.route.take_control_events():
            if event["kind"] == "action":
                self.route.sync_revision()
                received = time.monotonic_ns()
                before_stop=self.runtime.supervisor.stop_latched
                ack = self.dispatcher.dispatch_parsed(event["parsed_action"],received,
                    authenticated_participant=event["participant_id"],proof=self.proof)
                if event.get('priority_stop'):
                    action=event['parsed_action'].action
                    self.outcomes.append({'action':'priority-stop-dispatch','action_id':action.action_id,
                        'sequence':action.sequence,'source_ns':action.source_time_ns,
                        'native_received_ns':event['received_ns'],'dispatch_started_ns':received,
                        'dispatch_finished_ns':time.monotonic_ns(),'latched_before':before_stop,
                        'latched_after':self.runtime.supervisor.stop_latched,
                        'accepted':ack is not None and ack.accepted})
                if ack is not None:
                    self.ack_offer_drops += not self.route.transport.offer_dispatch_ack(ack)
            elif event["kind"] == "ack":
                self.ack_offer_drops += not self.client.offer_ack(event)
        self.dispatcher.tick(time.monotonic_ns())
        now_ns = time.monotonic_ns()
        snapshot = self.client.snapshot
        if (snapshot.stamp.calibration_revision <= self.initial_calibration
            and snapshot.reset_inputs_ready(now_ns) and now_ns >= self.next_calibration_ns):
            self.input_offer_drops += self.client.request_calibrate() is None
            self.next_calibration_ns = now_ns+250_000_000

    def acquire(self,label,now_ns):
        for side in ("left","right"):
            accepted = self.client.set_state("grip",side,True,source_ns=now_ns)
            self.input_offer_drops += not accepted
            self.pending[side] = {"label":label,"requested_ns":now_ns,"action_id":None}

    def acquisitions(self,shown,now_ns):
        grants = []
        snapshot = self.client.snapshot
        for side,pending in tuple(self.pending.items()):
            grant = snapshot.authority(side,now_ns)
            if grant is not None and grant.action_id == pending["action_id"]:
                self.outcomes.append({"action":pending["label"],"channel":side,"accepted":True,
                    "time_ns":now_ns,"action_id":grant.action_id,"stamp":grant.stamp.__dict__,
                    "anchor":{"position":grant.anchor.position,"orientation":grant.anchor.orientation},
                    "reference":grant.reference.__dict__,"observation_sequence":grant.observation_sequence,
                    "geometry":dict(self.selection.last.get(side,{}))})
                grants.append(grant)
                del self.pending[side]
                continue
            if now_ns-pending["requested_ns"] >= 500_000_000:
                self.outcomes.append({"action":pending["label"],"channel":side,"accepted":False,
                    "time_ns":now_ns,"reason":"no_qualified_native_acquisition_ack_500ms"})
                del self.pending[side]
                continue
            state = snapshot.state("grip",side)
            if pending["action_id"] is None and state is not None and state.pressed and shown is not None:
                capture = self.runtime.registry.capture(shown.reference)
                if capture is None or not capture.wrists_world:
                    continue
                origin,direction = capture_ray(capture,side)
                pending["action_id"] = self.client.request_grab(side,
                    WirePresentation(shown.reference,shown.presented_ns,shown.valid_until_ns),origin,direction)
                self.input_offer_drops += pending["action_id"] is None
        return grants

    def release(self,sides,now_ns):
        for side in sides:
            self.input_offer_drops += not self.client.set_state("grip",side,False,source_ns=now_ns)
            self.pending.pop(side,None)

    def button_b(self,pressed,now_ns):
        self.input_offer_drops += not self.client.set_state("b","global",pressed,source_ns=now_ns)

    def request_close(self):
        """Signal the client before any producer join can block teardown."""
        return self.client.request_close()

    def close(self):
        return {"client":self.client.close(),"ack_offer_drops":self.ack_offer_drops,
                "input_offer_drops":self.input_offer_drops,"pending_acquisitions":self.pending,
                "outcomes":self.outcomes}
