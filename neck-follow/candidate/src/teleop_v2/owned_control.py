"""Exclusive same-worker control ingress. Local capability is not SDK identity.

The native worker retains all existing queue producers and actual clock origin.
Both adapters use these strict decoders; only the selected route can deliver.
"""
from dataclasses import asdict,dataclass
import json,os,queue,time
from .transport import _identity,_integer,ParsedIntent
from .control_batch import ACTION_TOPIC,LEGACY_ACTION_TOPIC,ACK_TOPIC,LEGACY_ACK_TOPIC,parse_actions,parse_acks
from .intent_window import TOPIC as WINDOW_TOPIC,decode as decode_window
from .ingress_history import NativePoseWindow,POLICY as POSE_HISTORY_POLICY
from .operator_link import CLOCK_REQUEST,CLOCK_REPLY,FEEDBACK,feedback

POLICY='owned_native_control_v1'
SDK='sdk_data_v1'

@dataclass(frozen=True)
class ControlBinding:
    robot_id:str
    participant_id:str
    session_epoch:str
    clock_epoch:str
    config_hash:str
    model_hash:str
    scene_revision:int

    def __post_init__(self):
        for key,value in asdict(self).items():
            (_integer if key=='scene_revision'else _identity)(value,key)
        if self.participant_id!='operator':raise ValueError('owned_control_existing_operator_required')

    @classmethod
    def from_runtime(cls,runtime):
        s=runtime.supervisor
        if not s.connected:raise ValueError('owned_control_connected_runtime_required')
        return cls(s.robot_id,s.owner,s.session_epoch,s.source_clock_epoch,s.config_hash,s.model_hash,s.scene_revision)


def validate(policy,binding,browser_epoch):
    if policy is None:
        if binding is not None:raise ValueError('owned_control_binding_requires_policy')
        return None
    if policy!=POLICY or type(policy)is not str or type(binding)is not ControlBinding or binding.clock_epoch!=browser_epoch:
        raise ValueError('explicit_owned_control_identity_required')
    return binding


def worker_current(stop,ready,owners,generations,publisher,receiver,connected_state):
    return (not stop.is_set() and ready.is_set() and
        all(o.callbacks.current(g)for o,g in zip(owners,generations)) and
        publisher.connection_state==connected_state and receiver.connection_state==connected_state and
        'operator'in publisher.remote_participants and 'simulator'in receiver.remote_participants)


class NativeControlIngress:
    def __init__(self,channels,counts,rejected,trace,operator_link,*,intent_window=False,
                 policy=None,binding=None,active=lambda:True,worker_generation=(),clock=time.monotonic_ns):
        validate(policy,binding,None if operator_link is None else operator_link.browser_epoch)
        self.channels,self.counts,self.rejected,self.trace=channels,counts,rejected,trace
        self.link=operator_link;self.intent_window=intent_window;self.binding=binding
        self.policy=POLICY if policy is not None else SDK
        self.active,self.clock=active,clock;self.retired=False
        self.pose_histories={side:NativePoseWindow()for side in('left','right')}
        self.provenance=dict(policy=self.policy,worker_pid=os.getpid(),worker_generation=list(worker_generation))

    def retire(self):self.retired=True

    def _enter(self,route):
        if route!=self.policy:
            self.rejected('unselected_control_route');return False
        if self.retired or not self.active():
            self.retired=True;self.rejected('retired_control_ingress');return False
        return True

    def _bound(self,value,*,clock=False):
        if self.binding is None:return
        b=self.binding;stamp=value.get('stamp',value)
        if (value.get('robot_id')!=b.robot_id or value.get('participant_id')!=b.participant_id or
                any(stamp.get(k)!=getattr(b,k)for k in('session_epoch','config_hash','model_hash','scene_revision'))or
                clock and value.get('clock_epoch')!=b.clock_epoch):
            raise ValueError('owned_control_bound_identity')

    def _bound_wire(self,value,*,clock=False,owner_authority=False):
        if self.binding is None:return
        b=self.binding;stamp=getattr(value,'stamp',value)
        # Current endpoint capability is immutable. Individual action mapping and
        # permission-removing old stamps remain the unchanged owner's decision.
        if (value.robot_id!=b.robot_id or value.participant_id!=b.participant_id or
                any(getattr(stamp,k)!=getattr(b,k)for k in(('session_epoch',)if owner_authority else('session_epoch','config_hash','model_hash','scene_revision')))or
                clock and value.clock_epoch!=b.clock_epoch):
            raise ValueError('owned_control_bound_identity')

    def _handoff(self,name,value,prefix):
        channel=self.channels[name];before=channel.overwrites
        try:channel.put_nowait(value)
        except queue.Full:self.counts[prefix+'_dropped']+=1;return False
        self.counts[prefix+'_replaced']+=channel.overwrites-before;return True

    def _event(self,value):
        if self.policy==POLICY:value['control_provenance']=self.provenance.copy()
        return value

    def operator(self,raw,topic,principal,*,route,entry_ns=None):
        entry=self.clock()if entry_ns is None else entry_ns
        if not self._enter(route):return False
        if principal!='operator':self.rejected('unattributed_data');return False
        if self.link is not None and topic==CLOCK_REQUEST:
            if not self.link.robot_receive(raw,self.clock()):self.rejected('operator_clock_request');return False
            return True
        if topic in('teleop.action.v1','teleop.stop.v1',ACTION_TOPIC,LEGACY_ACTION_TOPIC):
            try:
                parsed=parse_actions(raw,topic,principal)
                if self.binding is not None:
                    for item in parsed:self._bound_wire(item.action,clock=True,owner_authority=True)
            except ValueError:
                self.trace.record_received(raw,entry,self.clock(),0,False,sender=self._received('actions'))
                self.rejected('invalid_action');return False
            parsed_ns=self.clock()
            if not self._enter(route):return False
            priority=topic=='teleop.stop.v1'
            for item in parsed:
                self.counts['actions_received']+=1
                event=self._event(dict(kind='action',participant_id=principal,data=item.raw,parsed_action=item,
                                      received_ns=self.clock(),priority_stop=priority))
                try:self.channels['received_stop'if priority else'received_actions'].put_nowait(event)
                except queue.Full:self.rejected('stop_receive_capacity'if priority else'action_receive_capacity')
            self.trace.record_received(raw,entry,parsed_ns,len(parsed),True,sender=self._received('actions'))
            return True
        if topic not in('teleop.intent.v1',WINDOW_TOPIC):self.rejected('unsupported_data_topic');return False
        try:
            window=None
            if topic==WINDOW_TOPIC:
                if not self.intent_window:raise ValueError('original_intent_window_not_selected')
                window=decode_window(raw);parsed=window[-1]
            else:parsed=ParsedIntent(raw)
            wire=parsed.wire
            if wire.participant_id!=principal:raise ValueError('intent_authenticated_sender')
            if self.binding is not None:
                for item in window or(parsed,):self._bound_wire(item.wire,clock=True)
            history=(self.pose_histories[wire.channel].observe_window(window,principal)if window is not None
                     else self.pose_histories[wire.channel].observe(parsed,principal))
        except ValueError:self.rejected('invalid_intent');return False
        if not self._enter(route):return False
        self.counts[wire.channel+'_received']+=1
        self._handoff('received_'+wire.channel,self._event(dict(kind='intent',participant_id=principal,
            parsed_intent=parsed,data=parsed.raw,received_ns=self.clock(),
            **({'original_wire_window':raw}if window is not None else{}),
            original_pose_history=history,pose_history_policy=POSE_HISTORY_POLICY)),'intent_handoff')
        return True

    def executor(self,raw,topic,principal,*,route,entry_ns=None):
        entry=self.clock()if entry_ns is None else entry_ns
        if not self._enter(route):return False
        if principal!='simulator':self.rejected('unattributed_ack');return False
        if self.link is not None:
            if topic==CLOCK_REPLY:
                if not self.link.operator_receive(raw):self.rejected('operator_clock_reply');return False
                return True
            if topic==FEEDBACK:
                try:
                    if self.binding is not None:self._bound(feedback(raw))
                except ValueError:self.rejected('operator_feedback');return False
                parsed=self.clock();writing=self.clock()
                accepted=self.link.operator_feedback(raw);written=self.clock()
                if self.policy==POLICY and getattr(self.trace,'identity_timing',False):
                    try:self.trace.record('local_feedback',entry,writing,written,0,len(raw),0,accepted,1,
                        packet=raw,callback_entry_ns=entry,post_parse_ns=parsed)
                    except Exception:
                        self.counts['feedback_trace_failures']=self.counts.get('feedback_trace_failures',0)+1
                        self.trace.dropped+=1
                if not accepted:self.rejected('operator_feedback');return False
                return True
        if topic not in('teleop.ack.v1',ACK_TOPIC,LEGACY_ACK_TOPIC):self.rejected('unattributed_ack');return False
        try:
            parsed=parse_acks(raw,topic)
            if self.binding is not None:
                for item in parsed:self._bound(json.loads(item))
        except ValueError:
            self.trace.record_received(raw,entry,self.clock(),0,False,sender=self._received('acks'))
            self.rejected('invalid_ack');return False
        parsed_ns=self.clock()
        if not self._enter(route):return False
        for item in parsed:
            self.counts['acks_received']+=1
            try:self.channels['received_acks'].put_nowait(self._event(dict(kind='ack',participant_id=principal,data=item,received_ns=self.clock())))
            except queue.Full:self.rejected('ack_receive_capacity')
        self.trace.record_received(raw,entry,parsed_ns,len(parsed),True,sender=self._received('acks'))
        return True

    def _received(self,kind):return ('local_receive_'if self.policy==POLICY else'receive_')+kind

    def local_operator(self,raw,topic):
        # Fixed inherited endpoint direction. No SDK packet/participant object.
        return self.operator(raw,topic,'operator',route=POLICY)

    def local_executor(self,raw,topic):return self.executor(raw,topic,'simulator',route=POLICY)
