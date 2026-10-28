"""Operator-host HTTP/native bridge. Never observes or commands a local plant.

All clock timestamps returned to the browser originate at the robot native
peer; action/intent bytes retain browser acquisition times. ACK and feedback
readers are independent from pixel encoding and browser request handlers.
"""
import base64,hashlib
from queue import Empty, Full, Queue
import threading
import time
from uuid import uuid4

from teleop_v2.actions import decode_action, priority_action
from teleop_v2.operator_link import OperatorEndpoint, feedback, pack, unpack
from teleop_v2.transport import _integer

class OperatorGateway:
    def __init__(self, control, *, feedback_observer=None,feedback_failure_observer=None):
        if set(control) != {'bootstrap','endpoint'} or type(control['endpoint']) is not OperatorEndpoint:
            raise ValueError('owned_operator_endpoint_and_bootstrap_required')
        self.bootstrap, self.endpoint = control['bootstrap'], control['endpoint']
        self.acks = Queue(maxsize=128)
        policy=self.bootstrap.get('ack_return_policy')
        if policy is not None and (policy!='ordered-stream-receipts-v1' or self.bootstrap.get('ordinary_transport_policy')!='ordered-websocket-v1'):
            raise ValueError('explicit_stream_ack_return_policy_required')
        self.stream_ack_return=policy=='ordered-stream-receipts-v1'
        wire_policy=self.bootstrap.get('intent_wire_policy')
        if wire_policy is not None and (wire_policy!='compact_original_history_v1' or
                self.bootstrap.get('intent_window_policy')!='original_browser_intent_window_v1' or
                self.bootstrap.get('ordinary_transport_policy')!='ordered-websocket-v1' or
                self.bootstrap.get('frame_transport_policy')!='latest-packet-push-v1'):
            raise ValueError('explicit_cloud_compact_intent_wire_policy')
        self.latest_feedback = None
        self.feedback_observer=feedback_observer;self.feedback_failure_observer=feedback_failure_observer
        self.clock_lock = threading.Lock()
        self.outgoing=Queue(maxsize=16);self.priority=Queue(maxsize=8)
        self.senders=[]
        self.counts = dict(acks=0,ack_losses=0,feedback=0,actions=0,intents=0,offer_losses=0,
                           priority_actions=0,priority_offer_losses=0,clock_requests=0,clock_failures=0,retired_offer_losses=0)
        self.failure = None
        self.retired=threading.Event()
        self._publishing=(threading.Event(),threading.Event())

    def retire(self):
        """Fence queued publication without waiting for an entered native call.

        Each sole writer reserves its own lane before checking the fence. False
        means a call may still be in flight; retirement never cancels or invents
        its receipt. Endpoint calls must remain bounded and nonblocking; failed
        teardown is reported separately if a writer outlives the existing join.
        """
        self.retired.set()
        for incoming,capacity in ((self.outgoing,16),(self.priority,8)):
            for _ in range(capacity):
                try:packets,result,done=incoming.get_nowait()
                except Empty:break
                result.extend([False]*len(packets))
                self.counts['retired_offer_losses']+=len(packets)
                done.set()
        return not any(active.is_set()for active in self._publishing)

    def run(self, stop):
        try:
            for priority in (False,True):
                thread=threading.Thread(target=self._publish,args=(stop,priority),daemon=True,
                    name='native-priority-writer' if priority else 'native-input-writer')
                thread.start();self.senders.append(thread)
            while not stop.is_set()and not self.retired.is_set():
                for _ in range(32):
                    try:sender,raw=self.endpoint.ack_receiver.get_nowait()
                    except Empty:break
                    self.counts['acks'] += 1
                    if self.stream_ack_return and (type(sender)is not str or not 1<=len(sender)<=128 or
                            any(not 33<=ord(c)<=126 for c in sender) or type(raw)is not bytes or not 1<=len(raw)<=1200):
                        self.counts['ack_losses']+=1;self.failure='bounded_native_ack_required';continue
                    try:self.acks.put_nowait(dict(sender=sender,bytes=base64.b64encode(raw).decode()))
                    except Full:
                        self.counts['ack_losses'] += 1
                        if self.stream_ack_return:self.failure='native_ack_return_overflow'
                feedback_started=time.monotonic_ns()
                try:raw=self.endpoint.feedback_in.get_nowait()
                except Empty:pass
                else:
                    feedback(raw)
                    self.latest_feedback=base64.b64encode(raw).decode()
                    self.counts['feedback'] += 1
                    self.observe_feedback('gateway_cache',raw,feedback_started,time.monotonic_ns())
                time.sleep(.002)
        except BaseException as error:
            if self.failure is None:self.failure=type(error).__name__+':'+str(error)[:256]
            stop.set()
        finally:
            self.retire()
            for thread in self.senders:thread.join(timeout=.5)
            if self.failure is None and any(thread.is_alive()for thread in self.senders):
                self.failure='native_input_writers_not_quiescent'

    def _publish(self,stop,priority):
        incoming=self.priority if priority else self.outgoing
        try:
            while not stop.is_set()and not self.retired.is_set():
                try:packets,result,done=incoming.get(timeout=.01)
                except Empty:continue
                try:
                    for kind,raw in packets:
                        active=self._publishing[int(priority)]
                        active.set()
                        try:
                            if stop.is_set()or self.retired.is_set():
                                offered=False
                                self.counts['retired_offer_losses']+=1
                            else:
                                try:offered=bool((self.endpoint.action_sender if kind=='action' else self.endpoint.intent_sender)(raw))
                                except (Full,RuntimeError,ValueError):offered=False
                                self.counts['priority_actions' if priority else 'actions' if kind=='action' else 'intents']+=1
                                self.counts['priority_offer_losses' if priority else 'offer_losses']+=not offered
                            result.append(offered)
                        finally:active.clear()
                finally:done.set()
        except BaseException as error:
            if self.failure is None:self.failure=type(error).__name__+':'+str(error)[:256]
            stop.set();self.retire()

    def clock(self, sent):
        if self.retired.is_set():raise ValueError('retired_operator_gateway')
        if not self.clock_lock.acquire(blocking=False):raise ValueError('clock_exchange_in_progress')
        try:
            source=int(sent);_integer(source,'browser_sent')
            nonce=uuid4().hex
            raw=pack(dict(kind='request',nonce=nonce,clock_epoch=self.bootstrap['clock_epoch'],local_sent_ns=source))
            self.endpoint.clock_out.put_nowait(raw);self.counts['clock_requests'] += 1
            deadline=time.monotonic()+1
            while not self.retired.is_set()and time.monotonic()<deadline:
                try:reply=unpack(self.endpoint.clock_in.get_nowait())
                except Empty:time.sleep(.002);continue
                if (reply['nonce']!=nonce or reply['local_sent_ns']!=source or
                    reply['browser_clock_epoch']!=self.bootstrap['clock_epoch']):continue
                return dict(epoch=reply['clock_epoch'],localSent=sent,nonce=nonce,
                    sourceReceived=str(reply['source_received_ns']),sourceSent=str(reply['source_sent_ns']),
                    lifetime='1000000000')
            raise TimeoutError('robot_clock_exchange_unavailable')
        except (ValueError,Full,TimeoutError):
            self.counts['clock_failures'] += 1
            raise
        finally:self.clock_lock.release()

    def confirm(self, raw):
        if self.retired.is_set():raise ValueError('retired_operator_gateway')
        value=unpack(raw)
        if value.get('kind')!='confirm' or value.get('clock_epoch')!=self.bootstrap['clock_epoch']:
            raise ValueError('clock_confirmation_identity')
        # Robot native peer owns challenge matching and four-timestamp proof.
        self.endpoint.clock_out.put_nowait(raw)

    def send(self, request, *, priority=False):
        if self.retired.is_set():raise ValueError('retired_operator_gateway')
        if type(request) is not list or not 1 <= len(request) <= (1 if priority else 20):
            raise ValueError('bounded_control_batch_required')
        packets=[]
        for packet in request:
            if type(packet) is not dict or packet.get('kind') not in ('action','intent'):
                raise ValueError('control_packet_fields')
            compact=set(packet)=={'kind','encoding','history'}
            if compact:
                if (priority or packet['kind']!='intent' or packet['encoding']!='compact_original_history_v1' or
                        self.bootstrap.get('intent_wire_policy')!='compact_original_history_v1'):
                    raise ValueError('compact_original_window_capability')
            elif set(packet) not in ({'kind','bytes'},{'kind','bytes','history'}):
                raise ValueError('control_packet_fields')
            if not compact:
                if type(packet['bytes']) is not str or len(packet['bytes'])>1600:raise ValueError('control_packet_size')
                raw=base64.b64decode(packet['bytes'],validate=True)
                if not 1<=len(raw)<=1200:raise ValueError('control_packet_size')
            if 'history' in packet:
                from teleop_v2.intent_window import POLICY,encode
                from teleop_v2.transport import ParsedIntent
                history=packet['history']
                if (priority or packet['kind']!='intent' or self.bootstrap.get('intent_window_policy')!=POLICY or
                        type(history) is not list or not 1<=len(history)<=3 or
                        any(type(v) is not str or not 1<=len(v)<=1600 for v in history)):
                    raise ValueError('original_window_capability_or_bounds')
                originals=tuple(ParsedIntent(base64.b64decode(v,validate=True)) for v in history)
                if compact:
                    if any(base64.b64encode(p.raw).decode()!=v for p,v in zip(originals,history)):
                        raise ValueError('compact_original_window_base64')
                elif originals[-1].raw!=raw:raise ValueError('original_window_latest_binding')
                raw=encode(originals)
            if priority and (packet['kind']!='action' or not priority_action(decode_action(raw))):
                raise ValueError('priority_permission_removal_required')
            packets.append((packet['kind'],raw))
        accepted=[];done=threading.Event()
        try:(self.priority if priority else self.outgoing).put_nowait((tuple(packets),accepted,done))
        except Full:return [False]*len(packets)
        if not done.wait(.12):raise TimeoutError('native_input_offer_receipt_unavailable')
        return accepted

    def stream_acks(self):
        # The existing single-stream semaphore owns this consumer. HTTP polls
        # never drain selected ACKs; run() remains the sole native reader.
        if not self.stream_ack_return:raise ValueError('explicit_stream_ack_return_policy_required')
        if self.retired.is_set():raise ValueError('retired_operator_gateway')
        if self.failure is not None:raise ValueError('native_ack_return_failed')
        return self._drain_acks(16)

    def _drain_acks(self,limit):
        acks=[]
        for _ in range(limit):
            try:acks.append(self.acks.get_nowait())
            except Empty:break
        return acks

    def _feedback_trace_failed(self):
        self.counts['feedback_trace_failures']=self.counts.get('feedback_trace_failures',0)+1
        if self.feedback_failure_observer is not None:
            try:self.feedback_failure_observer(self.counts['feedback_trace_failures'])
            except Exception:pass

    def observe_feedback(self,stage,raw,started,finished,request_id=None):
        if self.feedback_observer is None:return
        try:
            value=feedback(raw)
            self.feedback_observer(dict(kind='feedback_stage',schema='feedback-stage-v1',stage=stage,
                started_ns=started,finished_ns=finished,packet_sha256=hashlib.sha256(raw).hexdigest(),
                bytes=len(raw),original_ns=value['original_ns'],observation_sequence=value['observation_sequence'],
                lifecycle_observed_ns=value.get('lifecycle',{}).get('observed_ns'),request_id=request_id))
        except Exception:self._feedback_trace_failed()

    def feedback_snapshot(self,request_id):
        started=time.monotonic_ns();latest=self.latest_feedback
        if latest is not None and self.feedback_observer is not None:
            try:self.observe_feedback('stream_select',base64.b64decode(latest),started,time.monotonic_ns(),request_id)
            except Exception:self._feedback_trace_failed()
        return latest

    def poll(self):
        return dict(acks=[] if self.stream_ack_return else self._drain_acks(64),
                    feedback=self.latest_feedback,failure=self.failure)
