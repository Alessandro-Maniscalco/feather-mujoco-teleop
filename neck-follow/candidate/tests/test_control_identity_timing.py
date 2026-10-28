import ast
import asyncio
import hashlib
import json
from pathlib import Path
import queue
import threading
from types import SimpleNamespace

import pytest
from teleop_v2.actions import encode_action, encode_ack
from teleop_v2.control_batch import ACTION_TOPIC, ACK_TOPIC, LEGACY_ACTION_TOPIC, LEGACY_ACK_TOPIC, parse_actions, parse_acks, send_control, encode_batch
from teleop_v2.control_publish_trace import ControlPublishTrace, COLUMNS, IDENTITY_COLUMNS, MAX_IDENTITY_BYTES
from test_actions import ActionRig


def callback(trace, *, participant='operator', active=True, parse=parse_actions, callback_name='on_data'):
    # Compile the actual production callback; no SDK, owner, room or service.
    source=Path(__file__).parents[1]/'src/teleop_v2/loopback.py'
    native=next(n for n in ast.parse(source.read_text()).body if isinstance(n,ast.AsyncFunctionDef) and n.name=='_native_loop')
    fn=next(n for n in native.body if isinstance(n,ast.FunctionDef) and n.name==callback_name)
    fn.decorator_list=[]
    clock=iter(range(1000,100000,10))
    received=queue.Queue();rejected=[]
    ns=dict(time=SimpleNamespace(monotonic_ns=lambda:next(clock)),owners=[SimpleNamespace(callbacks=SimpleNamespace(current=lambda _:active))]*2,
            generations=[0,0],operator_link=None,CLOCK_REQUEST='clock',ACTION_TOPIC=ACTION_TOPIC,LEGACY_ACTION_TOPIC=LEGACY_ACTION_TOPIC,
            ACK_TOPIC=ACK_TOPIC,LEGACY_ACK_TOPIC=LEGACY_ACK_TOPIC,parse_actions=parse,parse_acks=parse_acks,publish_trace=trace,
            counts={'actions_received':0,'acks_received':0},channels={'received_actions':received,'received_stop':queue.Queue(),'received_acks':received},queue=queue,
            rejected=rejected.append)
    from teleop_v2.owned_control import NativeControlIngress,SDK
    ns['SDK']=SDK
    ns['ingress']=NativeControlIngress(ns['channels'],ns['counts'],rejected.append,trace,None,
        clock=ns['time'].monotonic_ns)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),str(source),'exec'),ns)
    return ns[callback_name],received,rejected,ns


def packet():
    rig=ActionRig();raw=encode_action(rig.action('focus',pressed=True,edge_generation=1,edge_source_ns=rig.now))
    return encode_batch([raw]),raw


def test_original_wire_digest_and_callback_entry_parse_boundary_are_exact():
    raw,item=packet();trace=ControlPublishTrace(identity_timing=True)
    call,q,errors,ns=callback(trace)
    call(SimpleNamespace(participant=SimpleNamespace(identity='operator'),topic=ACTION_TOPIC,data=raw))
    event=q.get_nowait();row=trace.rows[0]
    assert event['data']==item and event['received_ns']==1020
    assert row==('receive_actions',1000,None,1010,0,len(raw),0,True,1,hashlib.sha256(raw).hexdigest(),1000,1010)
    assert ns['counts']['actions_received']==1 and not errors


@pytest.mark.parametrize('participant,active',[('intruder',True),('operator',False)])
def test_unauthenticated_or_fenced_callback_never_acquires_a_digest(participant,active):
    trace=ControlPublishTrace(identity_timing=True);raw,_=packet()
    call,q,errors,ns=callback(trace,active=active)
    call(SimpleNamespace(participant=SimpleNamespace(identity=participant),topic=ACTION_TOPIC,data=raw))
    assert trace.seen==0 and q.empty() and ns['counts']['actions_received']==0


def test_malformed_authenticated_packet_records_failure_without_partial_delivery():
    raw,item=packet();bad=encode_batch([item,b'{}']);trace=ControlPublishTrace(identity_timing=True)
    call,q,errors,ns=callback(trace)
    call(SimpleNamespace(participant=SimpleNamespace(identity='operator'),topic=ACTION_TOPIC,data=bad))
    row=trace.rows[0]
    assert q.empty() and ns['counts']['actions_received']==0 and errors==['invalid_action']
    assert row[7:]==(False,0,hashlib.sha256(bad).hexdigest(),1000,1010)


@pytest.mark.parametrize('failed',[False,True])
def test_sender_exact_packet_and_publish_result_survive_identity_measurement(failed):
    async def run():
        stop=threading.Event();channel=queue.Queue();channel.put_nowait(b'one');channel.put_nowait(b'two')
        trace=ControlPublishTrace(identity_timing=True);counts={'sent':0};errors=[];observed=[]
        class Participant:
            async def publish_data(self,data,*,reliable,topic):
                observed.append((data,reliable,topic));stop.set()
                if failed:raise OSError('controlled SDK failure')
        await send_control('send_actions',Participant(),ACTION_TOPIC,'sent',channel=channel,stop=stop,fault=None,counts=counts,rejected=errors.append,trace=trace)
        raw=encode_batch([b'one',b'two']);row=trace.rows[0]
        assert observed==[(raw,True,ACTION_TOPIC)] and row[9]==hashlib.sha256(raw).hexdigest()
        assert row[10:]==(None,None) and row[7] is (not failed) and row[8]==2
        assert counts['sent']==(0 if failed else 2)
        assert errors==(['sent_publish_failed'] if failed else [])
    asyncio.run(run())


def test_default_nine_fields_schema_and_no_receive_records_remain_compatible(tmp_path):
    trace=ControlPublishTrace()
    trace.record('send_actions',1,2,3,0,4,0,True,1,packet=b'wire')
    trace.record_received(b'wire',4,5,1,True)
    trace.save_after_close(tmp_path/'old.json');r=json.loads((tmp_path/'old.json').read_text())
    assert trace.rows==[('send_actions',1,2,3,0,4,0,True,1)]
    assert r['columns']==COLUMNS and r['schema']=='control-publish-spans-v2' and trace.seen==1


def test_streamed_identity_schema_counts_and_failed_nonblocking_append(tmp_path):
    class Journal:
        archive='/immutable/archive';stream=13
        def __init__(self):self.rows=[]
        def append(self,row):
            self.rows.append(row);return len(self.rows)!=2
    journal=Journal();trace=ControlPublishTrace(journal=journal,identity_timing=True)
    trace.record('send_actions',1,2,3,0,4,0,True,1,packet=b'wire')
    trace.record_received(b'wire',4,5,1,True)
    trace.save_after_close(tmp_path/'new.json');r=json.loads((tmp_path/'new.json').read_text())
    assert r['schema']=='control-publish-spans-streamed-v2' and r['columns']==COLUMNS+IDENTITY_COLUMNS
    assert (r['records'],r['recorded'],r['dropped'],r['identity_unavailable'])==(2,1,1,0)
    assert r['producers']=={'send_actions':1,'receive_actions':1} and not r['identity_complete']
    assert all(len(row)==12 for row in journal.rows)
    with pytest.raises(FileExistsError):trace.save_after_close(tmp_path/'new.json')


def test_capacity_and_oversize_digest_failure_are_bounded_and_visible(tmp_path):
    trace=ControlPublishTrace(1,identity_timing=True)
    trace.record_received(b'one',1,2,1,True)
    trace.record_received(b'x'*(MAX_IDENTITY_BYTES+1),3,4,0,False)
    trace.save_after_close(tmp_path/'overflow.json');r=json.loads((tmp_path/'overflow.json').read_text())
    assert len(trace.rows)==1 and r['records']==2 and r['dropped']==1
    assert r['identity_unavailable']==1 and not r['identity_complete']


def test_loopback_selects_versioned_identity_timing_for_its_existing_journal():
    source=(Path(__file__).parents[1]/'src/teleop_v2/loopback.py').read_text()
    tree=ast.parse(source);calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='ControlPublishTrace']
    assert len(calls)==1 and next(k.value.value for k in calls[0].keywords if k.arg=='identity_timing') is True


@pytest.mark.parametrize('valid',[True,False])
def test_ack_callback_binds_the_original_batch_and_parse_result(valid):
    rig=ActionRig();action=rig.action('focus',pressed=True,edge_generation=1,edge_source_ns=rig.now)
    item=encode_ack(rig.send(action));raw=encode_batch([item] if valid else [item,b'{}'])
    trace=ControlPublishTrace(identity_timing=True)
    call,q,errors,ns=callback(trace,callback_name='on_ack')
    call(SimpleNamespace(participant=SimpleNamespace(identity='simulator'),topic=ACK_TOPIC,data=raw))
    row=trace.rows[0]
    assert row[0]=='receive_acks' and row[7] is valid
    assert row[8:]==((1 if valid else 0),hashlib.sha256(raw).hexdigest(),1000,1010)
    if valid:
        event=q.get_nowait();assert event['data']==item and event['received_ns']==1020
        assert ns['counts']['acks_received']==1 and not errors
    else:
        assert q.empty() and ns['counts']['acks_received']==0 and errors==['invalid_ack']
