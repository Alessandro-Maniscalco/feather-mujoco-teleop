"""Selected local plane through production parsing, queues, owner and clock."""
import asyncio
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from collections import defaultdict
from dataclasses import replace
import hashlib,json,queue,threading
from types import SimpleNamespace as NS
import pytest
from teleop_v2.owned_control import ControlBinding,NativeControlIngress,POLICY,SDK,validate,worker_current
from teleop_v2.actions import encode_action,encode_ack
from teleop_v2.control_batch import ACTION_TOPIC,ACK_TOPIC,encode_batch,send_control
from teleop_v2.control_publish_trace import ControlPublishTrace
from teleop_v2.operator_link import NativeOperatorLink,CLOCK_REQUEST,CLOCK_REPLY,FEEDBACK,pack,unpack
from teleop_v2.shared_frame_fifo import SharedFrameFifo
from teleop_v2.priority_queue import PriorityFifo
from test_actions import ActionRig
from test_operator_link import valid_feedback

class Latest(queue.Queue):
    overwrites=0

def setup(*,selected=True,active=lambda:True,real=False,intent_window=False):
    r=ActionRig();channels={name:queue.Queue(8)for name in ('received_actions','received_stop','received_acks','clock_proofs','clock_to_browser','view_feedback')}
    channels.update(received_left=Latest(),received_right=Latest())
    if real:channels.update(received_actions=SharedFrameFifo(64),received_stop=PriorityFifo(),received_acks=SharedFrameFifo(64))
    link=NativeOperatorLink(channels,'xr');errors=[];counts=defaultdict(int);trace=ControlPublishTrace(identity_timing=True)
    ingress=NativeControlIngress(channels,counts,errors.append,trace,link,policy=POLICY if selected else None,
        binding=ControlBinding.from_runtime(NS(supervisor=r.s))if selected else None,active=active,worker_generation=(3,4),intent_window=intent_window)
    return r,ingress,channels,counts,errors,trace

def close(channels):
    for value in channels.values():
        if hasattr(value,'close'):value.close()

@pytest.mark.parametrize('selected',[False,True])
def test_real_shared_queues_complete_action_owner_ack_originals_and_no_duplicates(selected):
    r,i,c,n,e,t=setup(selected=selected,real=True)
    try:
        originals=[]
        for _ in range(3):
            r.refresh();originals.append(encode_action(r.action('focus',pressed=True,edge_generation=r.states[('focus','global')][1],edge_source_ns=r.states[('focus','global')][2])))
        raw=encode_batch(originals);route=POLICY if selected else SDK
        assert i.operator(raw,ACTION_TOPIC,'operator',route=route)
        acks=[]
        for original in originals:
            event=c['received_actions'].get_nowait();assert event['data']==original
            assert ('control_provenance'in event)is selected
            ack=r.dispatcher.dispatch_parsed(event['parsed_action'],r.now,authenticated_participant=event['participant_id'],proof=r.proof)
            assert ack.accepted;acks.append(encode_ack(ack))
        assert c['received_actions'].qsize()==0
        assert i.executor(encode_batch(acks),ACK_TOPIC,'simulator',route=route)
        assert [c['received_acks'].get_nowait()['data']for _ in acks]==acks
        assert c['received_acks'].qsize()==0 and not e and n['actions_received']==n['acks_received']==3
        assert t.rows[0][9]==hashlib.sha256(raw).hexdigest()
        if selected:assert i.provenance['worker_generation']==[3,4]
    finally:close(c)

@pytest.mark.parametrize('field,value',[('robot_id','wrong'),('participant_id','other'),('session_epoch','old'),('clock_epoch','old')])
def test_selected_bound_original_identity_rejects_whole_batch(field,value):
    r,i,c,n,e,t=setup();first=r.action('focus',pressed=True,edge_generation=r.states[('focus','global')][1],edge_source_ns=r.states[('focus','global')][2])
    second=replace(first,sequence=first.sequence+1,**({field:value}if field in ('robot_id','participant_id','clock_epoch')else{'stamp':replace(first.stamp,**{field:value})}))
    assert not i.local_operator(encode_batch([encode_action(first),encode_action(second)]),ACTION_TOPIC)
    assert c['received_actions'].qsize()==0 and n['actions_received']==0 and e==['invalid_action']

@pytest.mark.parametrize('revision',[dict(calibration_revision=45),dict(grab_generation=45),dict(stop_generation=45)])
def test_mutable_authority_revisions_are_not_frozen_by_transport(revision):
    r,i,c,n,e,t=setup();a=r.action('grip','left',pressed=True,edge_generation=1,edge_source_ns=r.now)
    a=replace(a,stamp=replace(a.stamp,**revision));assert i.local_operator(encode_action(a),'teleop.action.v1')
    event=c['received_actions'].get_nowait()
    ack=r.dispatcher.dispatch_parsed(event['parsed_action'],r.now,authenticated_participant='operator',proof=r.proof)
    assert not ack.accepted and not r.s.channels['left'].grabbed

@pytest.mark.parametrize('selected',[False,True])
def test_wrong_route_role_topic_malformed_and_priority_mismatch_are_closed(selected):
    r,i,c,n,e,t=setup(selected=selected);route=POLICY if selected else SDK
    a=encode_action(r.action('stop'))
    assert not i.operator(a,'teleop.stop.v1','operator',route=SDK if selected else POLICY)
    assert not i.operator(a,'teleop.stop.v1','stranger',route=route)
    assert not i.executor(b'{}',ACK_TOPIC,'operator',route=route)
    assert not i.operator(a,ACTION_TOPIC,'operator',route=route)
    assert not i.operator(b'{}','teleop.stop.v1','operator',route=route)
    assert not i.operator(a,'unknown','operator',route=route)
    assert not i.executor(b'{}','unknown','simulator',route=route)
    assert c['received_actions'].qsize()==0 and c['received_stop'].empty()and c['received_acks'].qsize()==0

def test_receive_capacity_is_counted_without_unbounded_retry_or_overwrite():
    r,i,c,n,e,t=setup();c['received_actions']=queue.Queue(1)
    originals=[encode_action(r.action('focus',pressed=True,edge_generation=r.states[('focus','global')][1],edge_source_ns=r.states[('focus','global')][2]))for _ in range(3)]
    assert i.local_operator(encode_batch(originals),ACTION_TOPIC)
    assert c['received_actions'].get_nowait()['data']==originals[0]
    assert n['actions_received']==3 and e==['action_receive_capacity']*2

@pytest.mark.parametrize('phase',['before','after_parse'])
def test_retirement_is_irreversible_even_when_health_returns(phase):
    calls=[];healthy=[True]
    def active():
        calls.append(1);return healthy[0]and(phase!='after_parse'or len(calls)==1)
    r,i,c,n,e,t=setup(active=active)
    if phase=='before':healthy[0]=False
    raw=encode_action(r.action('stop'));assert not i.local_operator(raw,'teleop.stop.v1')
    healthy[0]=True;assert not i.local_operator(raw,'teleop.stop.v1')
    assert i.retired and c['received_stop'].empty()

@pytest.mark.parametrize('fault',['stop','ready','generation','publisher','receiver','operator','simulator'])
def test_existing_worker_media_roster_and_generation_fences(fault):
    stop=threading.Event();ready=threading.Event();ready.set();generation=[3,4]
    owners=[NS(callbacks=NS(current=lambda g:g==generation[0])),NS(callbacks=NS(current=lambda g:g==generation[1]))]
    p=NS(connection_state=1,remote_participants={'operator':1});r=NS(connection_state=1,remote_participants={'simulator':1})
    assert worker_current(stop,ready,owners,(3,4),p,r,1)
    if fault=='stop':stop.set()
    elif fault=='ready':ready.clear()
    elif fault=='generation':generation[0]=5
    elif fault=='publisher':p.connection_state=0
    elif fault=='receiver':r.connection_state=0
    elif fault=='operator':p.remote_participants.clear()
    else:r.remote_participants.clear()
    assert not worker_current(stop,ready,owners,(3,4),p,r,1)

def test_local_priority_sender_does_not_wait_for_stalled_ordinary_sender():
    async def run():
        r,i,c,n,e,t=setup(real=True);stop=threading.Event();stall=threading.Event();stall.set()
        ordinary=queue.Queue();ordinary.put(encode_action(r.action('focus',pressed=True,edge_generation=r.states[('focus','global')][1],edge_source_ns=r.states[('focus','global')][2])))
        priority=PriorityFifo();raw=encode_action(r.action('stop'));priority.put_nowait(raw)
        kwargs=dict(stop=stop,counts=n,rejected=e.append,trace=t,delivery=i.local_operator)
        blocked=asyncio.create_task(send_control('send_actions',None,ACTION_TOPIC,'actions_sent',channel=ordinary,fault=stall,**kwargs))
        try:
            def deliver(packet,topic):
                result=i.local_operator(packet,topic);stop.set();return result
            await send_control('send_stop',None,'teleop.stop.v1','stops_sent',channel=priority,fault=None,**dict(kwargs,delivery=deliver))
            event=c['received_stop'].get_nowait();assert event['data']==raw and event['priority_stop']
            assert c['received_actions'].qsize()==0 and n['stops_sent']==1
            assert r.dispatcher.dispatch_parsed(event['parsed_action'],r.now,authenticated_participant='operator',proof=r.proof).accepted
            assert r.s.stop_latched
        finally:blocked.cancel();await asyncio.gather(blocked,return_exceptions=True);priority.close();close(c)
    asyncio.run(run())

def test_local_clock_keeps_four_original_timestamps_and_rejects_replay(monkeypatch):
    import teleop_v2.operator_link as ol
    r,i,c,n,e,t=setup();a=2**60+123;b=a+100_000_000;c_sent=b+10_000;d=a+500_000;e_sent=d+10_000;f=b+900_000
    times=iter([b,c_sent,f]);i.clock=lambda:next(times)
    monkeypatch.setattr(ol,'time',NS(monotonic_ns=lambda:c_sent))
    # Entry and robot receipt are distinct actual native reads.
    i.clock=lambda:b
    request=pack(dict(kind='request',nonce='once',clock_epoch='xr',local_sent_ns=a))
    assert i.local_operator(request,CLOCK_REQUEST);reply=i.link.replies.get_nowait()
    assert i.local_executor(reply,CLOCK_REPLY)and c['clock_to_browser'].get_nowait()==reply
    i.clock=lambda:f
    confirm=pack(dict(kind='confirm',nonce='once',clock_epoch='xr',browser_received_ns=d,browser_sent_ns=e_sent))
    assert i.local_operator(confirm,CLOCK_REQUEST)
    exchange=c['clock_proofs'].get_nowait()
    assert (exchange.robot_sent_ns,exchange.browser_received_ns,exchange.browser_sent_ns,exchange.robot_received_ns)==(c_sent,d,e_sent,f)
    assert not i.local_operator(confirm,CLOCK_REQUEST)
    assert not i.local_operator(pack(dict(kind='request',nonce='bad',clock_epoch='wrong',local_sent_ns=a)),CLOCK_REQUEST)

def test_exact_feedback_is_bound_and_original_clock_is_not_source_clock():
    r,i,c,n,e,t=setup();value=valid_feedback();value['robot_id']='sim';value['stamp']['session_epoch']=r.s.session_epoch
    raw=pack(value);assert i.local_executor(raw,FEEDBACK)and c['view_feedback'].get_nowait()==raw
    value['stamp']['session_epoch']='retired';assert not i.local_executor(pack(value),FEEDBACK)

def test_original_pose_window_and_latest_slot_use_common_strict_ingress():
    from test_ingress_history import setup as poses
    from teleop_v2.intent_window import encode,TOPIC
    rig,proof,newest,event,parsed=poses();r,i,c,n,e,t=setup(intent_window=True)
    i.binding=ControlBinding.from_runtime(NS(supervisor=rig.s))
    parsed=parsed[-3:];raw=encode(tuple(parsed));assert i.local_operator(raw,TOPIC)
    got=c['received_left'].get_nowait()
    assert got['data']==parsed[-1].raw and got['original_wire_window']==raw
    assert [p.raw for p in got['original_pose_history']]==[p.raw for p in parsed]
    assert got['control_provenance']['policy']==POLICY
    wrong=replace(parsed[-1].wire,session_epoch='retired')
    from teleop_v2.transport import encode_intent
    assert not i.local_operator(encode_intent(wrong),'teleop.intent.v1')

@pytest.mark.parametrize('policy,binding,epoch',[(POLICY,None,'xr'),('bad',None,'xr'),(None,ControlBinding('sim','operator','session','xr','config','model',0),'xr'),(POLICY,ControlBinding('sim','operator','session','xr','config','model',0),'other')])
def test_explicit_selection_and_actual_binding_required(policy,binding,epoch):
    with pytest.raises(ValueError):validate(policy,binding,epoch)

def test_selected_trace_is_honestly_local_and_legacy_schema_unchanged(tmp_path):
    r,i,c,n,e,t=setup();t.delivery_provenance=dict(i.provenance,binding=vars(i.binding))
    raw=encode_action(r.action('stop'));assert i.local_operator(raw,'teleop.stop.v1')
    path=tmp_path/'local.json';t.save_after_close(path);v=json.loads(path.read_text())
    assert v['schema']=='owned-control-delivery-spans-v1'and 'local_entry_ns'in v['columns']and 'callback_entry_ns'not in v['columns']
    assert v['rows'][0][0]=='local_receive_actions'and v['delivery_provenance']['binding']['session_epoch']==r.s.session_epoch
    legacy=ControlPublishTrace(identity_timing=True);path=tmp_path/'legacy.json';legacy.save_after_close(path)
    assert json.loads(path.read_text())['schema']=='control-publish-spans-v3'

@pytest.mark.parametrize('kind',['stop','b'])
def test_priority_removal_keeps_legacy_old_model_config_and_scene_stamp_semantics(kind):
    r,i,c,n,e,t=setup();a=r.action(kind,**(dict(pressed=True,edge_generation=1,edge_source_ns=r.now)if kind=='b'else{}))
    a=replace(a,stamp=replace(a.stamp,model_hash='old-model',config_hash='old-config',scene_revision=99))
    assert i.local_operator(encode_action(a),'teleop.stop.v1')
    event=c['received_stop'].get_nowait();ack=r.dispatcher.dispatch_parsed(event['parsed_action'],r.now,authenticated_participant='operator',proof=r.proof)
    assert ack.accepted and r.s.stop_latched

@pytest.mark.parametrize('age,accepted',[(199_000_000,True),(200_000_000,False)])
def test_local_delivery_does_not_renew_original_action_expiry(age,accepted):
    r,i,c,n,e,t=setup();a=r.action('stop');r.refresh(r.now+age)
    assert i.local_operator(encode_action(a),'teleop.stop.v1')
    event=c['received_stop'].get_nowait();ack=r.dispatcher.dispatch_parsed(event['parsed_action'],r.now,authenticated_participant='operator',proof=r.proof)
    assert ack.accepted is accepted and r.s.stop_latched is accepted

@pytest.mark.parametrize('field,value',[('robot_id','other'),('participant_id','other'),('session_epoch','old'),('config_hash','old'),('model_hash','old'),('scene_revision',99)])
def test_exact_ack_binding_cannot_rebind_the_selected_endpoint(field,value):
    r,i,c,n,e,t=setup();ack=r.send(r.action('stop'));obj=json.loads(encode_ack(ack));obj[field]=value
    assert not i.local_executor(json.dumps(obj,separators=(',',':')).encode(),'teleop.ack.v1')
    assert c['received_acks'].qsize()==0

def test_actual_native_route_constructor_threads_connected_identity_without_freezing_authority(monkeypatch):
    import native_route as m
    from test_native_route_revision import Renderer
    from teleop_v2.media import CaptureRegistry
    from data_rebuild import PreparedData
    r=ActionRig();r.model=NS(xml='unused',identity='model');r.period_ns=10_000_000;r.supervisor=r.s
    r.profile=NS(raw={'operator_control_delivery_policy':POLICY});r.registry=CaptureRegistry()
    class Render(Renderer):
        def __init__(self,*args,**kwargs):super().__init__(*args,**kwargs);self.closed=False;self.model_hash='model';self.camera_mount=kwargs['camera_mount'];self.process=NS(exitcode=None)
    class Transport:
        def __init__(self,*args,**kwargs):
            self.kwargs=kwargs;self.control_delivery_policy=kwargs.get('control_delivery_policy');self.control_binding=kwargs.get('control_binding')
            self.closed=False;self.executor_period_ns=kwargs['executor_period_ns'];self.intent_window=False;self.control_lane_policy=None;self.video_max_bitrate=kwargs['video_max_bitrate'];self.action_handoff_policy=None;self.image_detail=None
            self.channels={'view_rgb':None};self.process=NS(exitcode=None);self.server=NS(poll=lambda:None)
        def close(self):return {}
    monkeypatch.setattr(m,'RenderWorker',Render);monkeypatch.setattr(m,'LoopbackTransport',Transport)
    route=m.NativeRoute(r,'unused',browser_clock_epoch='xr')
    assert route.transport.control_delivery_policy==POLICY and route.transport.control_binding==ControlBinding.from_runtime(r)
    # Exercise real adoption method against metadata from the same factories.
    import data_rebuild
    monkeypatch.setattr(data_rebuild,'RenderWorker',Render);monkeypatch.setattr(data_rebuild,'LoopbackTransport',Transport)
    from teleop_v2.rendering import stereo_for_profile
    route.render.profile=stereo_for_profile(r.profile)
    prepared=PreparedData(route.transport,route.render,'xr',r.period_ns,1,2)
    r.s.calibration_revision+=1
    assert m.NativeRoute.from_prepared(r,prepared).transport is route.transport
    route.transport.control_delivery_policy=None
    with pytest.raises(ValueError,match='prepared_data_context_or_health'):m.NativeRoute.from_prepared(r,prepared)
    route.transport.control_delivery_policy=POLICY;route.transport.control_binding=replace(route.transport.control_binding,session_epoch='retired')
    with pytest.raises(ValueError,match='prepared_data_context_or_health'):m.NativeRoute.from_prepared(r,prepared)

def test_data_rebuild_threads_only_existing_fresh_owned_identity(monkeypatch,tmp_path):
    import data_rebuild as m
    from test_data_rebuild import rig
    calls,entered,release,old=rig(monkeypatch)
    base=m.LoopbackTransport;seen=[]
    class Transport(base):
        def __init__(self,*args,**kwargs):seen.append(kwargs);super().__init__(*args,**kwargs)
    monkeypatch.setattr(m,'LoopbackTransport',Transport)
    binding=ControlBinding('sim','operator','fresh-session','xr','config','model',0)
    build=m.DataRebuild(tmp_path/'new',xml='xml',model_hash='model',browser_clock_epoch='xr',executor_period_ns=10_000_000,intent_window=False,control_delivery_policy=POLICY,control_binding=binding)
    build.thread.join(2);assert not build.thread.is_alive()
    assert seen[0]['control_delivery_policy']==POLICY and seen[0]['control_binding']==binding
    result=build.take();assert type(result)is m.PreparedData;result.transport.close();result.renderer.close()

@pytest.mark.parametrize('kind,channel',[('focus','global'),('tracking','left'),('grip','left')])
def test_old_stamp_false_loss_or_release_remains_an_owner_cancellation(kind,channel):
    r,i,c,n,e,t=setup();r.refresh()
    stream=(kind,channel);prior=r.states.get(stream,(True,0,r.now-1_000_000))
    a=r.action(kind,channel,pressed=False,edge_generation=prior[1]+1,edge_source_ns=r.now)
    a=replace(a,stamp=replace(a.stamp,model_hash='old',config_hash='old',scene_revision=99))
    assert i.local_operator(encode_action(a),'teleop.action.v1')
    event=c['received_actions'].get_nowait();ack=r.dispatcher.dispatch_parsed(event['parsed_action'],r.now,authenticated_participant='operator',proof=r.proof)
    assert ack.accepted

@pytest.mark.parametrize('field,value',[('config_hash','wrong'),('model_hash','wrong'),('scene_revision',99)])
def test_ordinary_mapping_error_still_produces_original_owner_negative_ack(field,value):
    r,i,c,n,e,t=setup();r.refresh()
    a=r.action('grip','left',pressed=True,edge_generation=1,edge_source_ns=r.now)
    a=replace(a,stamp=replace(a.stamp,**{field:value}))
    assert i.local_operator(encode_action(a),'teleop.action.v1')
    event=c['received_actions'].get_nowait();ack=r.dispatcher.dispatch_parsed(event['parsed_action'],r.now,authenticated_participant='operator',proof=r.proof)
    assert not ack.accepted and ack.reason=='action_generation'
    raw=encode_ack(ack);assert i.local_executor(raw,'teleop.ack.v1')and c['received_acks'].get_nowait()['data']==raw


def production_function(name,namespace):
    import ast
    import teleop_v2.loopback as m
    tree=ast.parse(Path(m.__file__).read_text());native=next(n for n in tree.body if isinstance(n,ast.AsyncFunctionDef)and n.name=='_native_loop')
    fn=next(n for n in ast.walk(native)if isinstance(n,ast.AsyncFunctionDef)and n.name==name)
    namespace.update(asyncio=asyncio,queue=queue,__package__='teleop_v2')
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),m.__file__+'#'+name,'exec'),namespace)
    return namespace[name]

@pytest.mark.parametrize('lane',['pose','clock_request','clock_reply','feedback'])
def test_actual_native_worker_lane_functions_use_selected_local_endpoint(lane):
    r,i,c,n,e,t=setup();stop=threading.Event();seen=[]
    if lane=='pose':
        from test_ingress_history import setup as poses
        rig,proof,newest,event,parsed=poses();raw=parsed[-1].raw;i.binding=ControlBinding.from_runtime(NS(supervisor=rig.s));topic='teleop.intent.v1'
    elif lane=='clock_request':raw=pack(dict(kind='request',nonce='one',clock_epoch='xr',local_sent_ns=100));topic=CLOCK_REQUEST
    elif lane=='clock_reply':
        assert i.local_operator(pack(dict(kind='request',nonce='one',clock_epoch='xr',local_sent_ns=100)),CLOCK_REQUEST)
        raw=i.link.replies.get_nowait();topic=CLOCK_REPLY
    else:
        value=valid_feedback();value['robot_id']='sim';value['stamp']['session_epoch']=r.s.session_epoch;raw=pack(value);topic=FEEDBACK
    original=i.local_operator if lane in('pose','clock_request')else i.local_executor
    def deliver(packet,which):
        seen.append((packet,which));result=original(packet,which);stop.set();return result
    if lane in('pose','clock_request'):i.local_operator=deliver
    else:i.local_executor=deliver
    channel=queue.Queue();channel.put(raw)
    ns=dict(cfg={'control_delivery_policy':POLICY},stop=stop,ingress=i,counts=n,rejected=e.append,CLOCK_REQUEST=CLOCK_REQUEST)
    if lane=='pose':
        ns.update(channels={'send_left':channel},data_stalls={'left':threading.Event()},receiver=NS(local_participant=None))
        asyncio.run(production_function('send_arm',ns)('left'))
        assert c['received_left'].get_nowait()['data']==raw
    else:asyncio.run(production_function('send_operator_lane',ns)(channel,None,topic))
    assert seen==[(raw,topic)]and not e

@pytest.mark.parametrize('name,topic',[('send_actions',ACTION_TOPIC),('send_acks',ACK_TOPIC)])
def test_real_control_sender_uses_local_delivery_and_preserves_tail(name,topic):
    async def run():
        r,i,c,n,e,t=setup();stop=threading.Event();source=queue.Queue()
        r.refresh();a=r.action('focus',pressed=True,edge_generation=0,edge_source_ns=r.states[('focus','global')][2])
        raw=encode_action(a)if name=='send_actions'else encode_ack(r.send(a));source.put(raw)
        delivery=i.local_operator if name=='send_actions'else i.local_executor
        def deliver(packet,which):result=delivery(packet,which);stop.set();return result
        await send_control(name,None,topic,'sent',channel=source,stop=stop,fault=None,counts=n,rejected=e.append,trace=t,delivery=deliver)
        target='received_actions'if name=='send_actions'else'received_acks'
        assert c[target].get_nowait()['data']==raw and n['sent']==1 and not e
        assert t.rows[-1][0]=='local_'+name and t.rows[-1][7]is True
    asyncio.run(run())

def test_selected_native_finalizer_retires_ingress_before_owned_teardown():
    from test_loopback_terminal_telemetry import original_finalizer
    from teleop_v2.media_receiver_trace import NativeReceiverTrace
    r,i,c,n,e,t=setup();events=[]
    def retire():events.append('retire');i.retired=True
    i.retire=retire
    async def rooms(_):assert i.retired;events.append('rooms')
    ns=dict(cfg={'control_delivery_policy':POLICY,'control_publish_trace_path':'unused','video_max_bitrate':8_000_000},ingress=i,pixel_writer=None,
        close_room_owners=rooms,owners=[],native=NS(close=lambda _:events.append('native')),
        publish_trace=NS(save_after_close=lambda _:events.append('trace'),delivery_provenance=i.provenance),
        time=NS(monotonic_ns=lambda:100),channels={'status':None,'telemetry':NS(put_nowait=lambda _:events.append('terminal'))},
        _offer_latest=lambda _,v:events.append('closed'),counts={},reject_counts={},codecs=[],video_counters=[],decode_timing={},unidentified_decodes=[],unidentified_decodes_overflow=0,operator_link=None,receiver_trace=NativeReceiverTrace(),receiver_video_stats=[])
    asyncio.run(original_finalizer(ns)());assert events==['retire','rooms','native','trace','terminal','closed']

def test_real_constructor_refuses_mode_binding_errors_before_any_owner_or_output(tmp_path):
    from teleop_v2.loopback import LoopbackTransport
    for mode,binding in [(POLICY,None),('unknown',None),(None,ControlBinding('sim','operator','session','xr','config','model',0))]:
        with pytest.raises(ValueError):LoopbackTransport(tmp_path/'absent',browser_clock_epoch='xr',control_delivery_policy=mode,control_binding=binding)
    assert not(tmp_path/'absent').exists()

@pytest.mark.parametrize('value',[False,True,0,'sdk_data_v1','other',{}])
def test_profile_policy_requires_explicit_owned_literal(value,tmp_path):
    from teleop_v2.model import SimulationProfile
    path=Path(__file__).parents[1]/'profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json'
    raw=json.loads(path.read_text());raw['operator_control_delivery_policy']=value
    bad=tmp_path/'bad.json';bad.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(bad)

def test_selected_profile_restores25ms_and_legacy_profiles_keep_sdk_default():
    from teleop_v2.model import SimulationProfile
    root=Path(__file__).parents[1]/'profiles'
    selected=SimulationProfile.load(root/'normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json')
    assert selected.raw['operator_control_delivery_policy']==POLICY and selected.raw['operator_state_heartbeat_ns']==25_000_000
    other=SimulationProfile.load(root/'normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json')
    assert 'operator_control_delivery_policy'not in other.raw and other.raw['operator_state_heartbeat_ns']==50_000_000

def test_retired_or_unconnected_runtime_cannot_supply_a_fresh_capability():
    r=ActionRig();r.s.connected=False
    with pytest.raises(ValueError,match='connected_runtime_required'):ControlBinding.from_runtime(NS(supervisor=r.s))


def test_exact_local_owner_ack_crosses_real_gateway_server_and_node_client(monkeypatch,tmp_path):
    import test_stream_ack_return as peer
    from teleop_v2.actions import decode_ack
    decode_ack(peer.RAW)  # Validate the fabricated fixture before replacing it with this test's owner ACK.
    from teleop_v2.loopback import ClientAckReceiver
    r,i,c,n,e,t=setup();ack=encode_ack(r.send(r.action('stop')));base=peer.selected
    class NativeReader:
        def put(self,item):
            sender,raw=item;assert sender=='simulator'
            assert i.local_executor(raw,'teleop.ack.v1')
        def get_nowait(self):return ClientAckReceiver(c['received_acks']).get_nowait()
    def selected():
        value=base();value['endpoint']=replace(value['endpoint'],ack_receiver=NativeReader());return value
    monkeypatch.setattr(peer,'selected',selected);monkeypatch.setattr(peer,'RAW',ack)
    # Real Node ControlHttp and real server; onAck remains an observer returning
    # false, so this proves original ACK return, not client authority admission.
    peer.test_actual_node_client_receives_exact_owner_ack_through_real_server(monkeypatch,tmp_path)
    assert n['acks_received']==1 and not e


def test_finite_local_ack_backlog_yields_to_existing_independent_priority_task():
    async def run():
        r,i,c,n,e,t=setup();c['received_acks']=queue.Queue(512);stop=threading.Event()
        source=queue.Queue(512);priority=queue.Queue(8)
        ack=encode_ack(r.send(r.action('stop')));raw=encode_action(r.action('stop'))
        for _ in range(512):source.put_nowait(ack)
        stopped=[]
        def acks(packet,topic):
            ok=i.local_executor(packet,topic)
            if not stopped and priority.empty():priority.put_nowait(raw)
            return ok
        def stops(packet,topic):
            stopped.append(n['acks_received']);ok=i.local_operator(packet,topic);stop.set();return ok
        common=dict(stop=stop,fault=None,counts=n,rejected=e.append,trace=t)
        await asyncio.gather(send_control('send_acks',None,ACK_TOPIC,'acks_sent',channel=source,delivery=acks,**common),
            send_control('send_stop',None,'teleop.stop.v1','stops_sent',channel=priority,delivery=stops,**common))
        assert stopped==[12]  # One original bounded packet, then priority runs.
        assert source.qsize()+c['received_acks'].qsize()==512 and not e
    asyncio.run(run())


def _intent_identity_ingress():
    from test_ingress_history import setup as poses
    from teleop_v2.intent_window import encode,TOPIC
    rig,_,_,_,originals=poses();_,ingress,channels,counts,errors,_=setup(intent_window=True)
    ingress.binding=ControlBinding.from_runtime(NS(supervisor=rig.s))
    rows=tuple(originals[-3:]);raw=encode(rows)
    assert ingress.local_operator(raw,TOPIC)
    assert channels['received_left'].get_nowait()['original_wire_window']==raw
    assert counts['left_received']==1 and not errors
    return ingress,channels,counts,errors,rows


def _retired_intent(row,field):
    from teleop_v2.transport import ParsedIntent,encode_intent
    value='retired-session' if field=='session_epoch' else 'retired-clock'
    changed=ParsedIntent(encode_intent(replace(row.wire,**{field:value})))
    assert changed.wire==replace(row.wire,**{field:value})
    return changed


def _assert_intent_refused(ingress,channels,counts,errors,raw,topic):
    history=tuple(ingress.pose_histories['left'].rows)
    assert not ingress.local_operator(raw,topic)
    assert channels['received_left'].empty()
    assert counts['left_received']==1 and errors==['invalid_intent']
    assert tuple(ingress.pose_histories['left'].rows)==history


@pytest.mark.parametrize('field',['session_epoch','clock_epoch'])
@pytest.mark.parametrize('window',[False,True])
def test_retired_intent_identity_rejected_before_handoff(field,window):
    from teleop_v2.intent_window import encode,decode,TOPIC
    ingress,channels,counts,errors,rows=_intent_identity_ingress()
    changed=tuple(_retired_intent(row,field) for row in rows)
    if window:
        raw=encode(changed)
        assert tuple(p.raw for p in decode(raw))==tuple(p.raw for p in changed)
    else:raw=changed[-1].raw
    _assert_intent_refused(ingress,channels,counts,errors,raw,TOPIC if window else 'teleop.intent.v1')


@pytest.mark.parametrize('field',['session_epoch','clock_epoch'])
@pytest.mark.parametrize('index',[0,1])
def test_mixed_intent_window_rejected_with_current_newest(field,index):
    import struct
    from teleop_v2.intent_window import MAGIC,TOPIC,decode
    ingress,channels,counts,errors,rows=_intent_identity_ingress()
    changed=list(rows);changed[index]=_retired_intent(changed[index],field)
    # Construct invalid mixed-identity wire bytes: the public encoder refuses them.
    raw=MAGIC+bytes([len(changed)])+b''.join(struct.pack('!H',len(p.raw))+p.raw for p in changed)
    with pytest.raises(ValueError,match='original_window_identity_or_order'):decode(raw)
    assert changed[-1].raw==rows[-1].raw
    _assert_intent_refused(ingress,channels,counts,errors,raw,TOPIC)
