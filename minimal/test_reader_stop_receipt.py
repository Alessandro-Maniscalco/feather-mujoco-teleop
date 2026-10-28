"""Candidate reader, injected owner stall, original receipt; not timing qualification."""
import threading, time, copy
from collections import defaultdict
from dataclasses import replace
from queue import Empty, Queue
from types import SimpleNamespace as NS
import numpy as np
import runtime
from runtime import MinimalRuntime, configuration
from transaction_test_support import CANDIDATE, initial, Recorder
from teleop_v2.actions import WireAction, encode_action
from teleop_v2.owned_control import NativeControlIngress, SDK
from teleop_v2.loopback import LoopbackTransport
from native_route import NativeRoute
from browser_actions import BrowserActions
from records import StreamMinimalPhysics
from teleop_v2.body_physics_record import decode
import qualify_record, rhoda_readback


def test_reader_rejects_ingress_to_stop_over_65ms(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE), workers=False) as rt:
        f=initial(rt)
        t=LoopbackTransport.__new__(LoopbackTransport); t.control_poll_limit=32; t.control_handoff_capacity=64
        t.channels={n:Queue() for n in ('status','received_stop','received_actions','received_acks','received_left','received_right','capture','decoded')}
        t.take_browser_clock_receipt=lambda:(_ for _ in ()).throw(Empty()); t.offer_dispatch_ack=lambda a:True
        route=NativeRoute.__new__(NativeRoute); route.runtime=rt; route.transport=t; route.closed=False; route.health_fault=None
        route.control_handoff_capacity=64; route.control_events=[]; route.counts=defaultdict(int); route.next_capture_ns=float('inf')
        route.sync_revision=lambda:None; route._child_fault=lambda:None; route.record=lambda x:None; route.render=NS(status=lambda:[])
        bridge=BrowserActions.__new__(BrowserActions); bridge.closed=False; bridge.runtime=rt; bridge.dispatcher=f.dispatch
        bridge.route=route; bridge.proof=f.proof; bridge.counts=defaultdict(int); bridge.rows=[]; bridge._body_owner=True; bridge._reset_blockers=False
        rejected=[]; trace=NS(record_received=lambda *a,**k:None)
        ingress=NativeControlIngress(t.channels,defaultdict(int),rejected.append,trace,None)
        entered=threading.Event(); queued=threading.Event(); producer_result=[]; callback_entries=[]
        stamp=replace(rt.supervisor.stamp('left'),grab_generation=0)
        def producer():
            assert entered.wait(2)
            now=time.monotonic_ns(); action=WireAction('b','stop-during-enable','sim','operator','global',stamp,1,now,'xr',pressed=True,edge_generation=0,edge_source_ns=now)
            entry=time.monotonic_ns(); callback_entries.append(entry)
            producer_result.append(ingress.operator(encode_action(action),'teleop.stop.v1','operator',route=SDK,entry_ns=entry))
            queued.set()
        thread=threading.Thread(target=producer); thread.start(); rearm=rt.native.rearm_at_rest
        def delayed(*args,**kwargs):
            entered.set(); assert queued.wait(2); time.sleep(.09)
            return rearm(*args,**kwargs)
        monkeypatch.setattr(rt.native,'rearm_at_rest',delayed)
        try:
            f.health(); print('pre_enable',rt.supervisor.enable_ready(time.monotonic_ns()),rt.actions._operation_eligible(time.monotonic_ns()),rt.at_rest(time.monotonic_ns()), rt.collision_result, rt.faults, flush=True); ack=f.state('y',True); print('enable_reason',ack.reason,rt.operations.reason,list(rt.events)[-3:],flush=True); assert ack.accepted, ack
            thread.join(2); assert not thread.is_alive() and producer_result==[True] and not rejected
            packets,_=route.poll(time.monotonic_ns(),actions_only=True); bridge.pump(packets)
            row=next(r for r in bridge.rows if r['kind']=='action'); assert row['ack']['accepted'] and rt.supervisor.stop_latched
            rec=Recorder(); sink=StreamMinimalPhysics(rt,rec); rt.step(sink=sink.record)
            samples=[decode(data) for name,data in rec.rows if name=='complete-body-physics-substeps']
            assert len(samples)==20
            proof=dict(epoch='xr',lower=0,upper=0,established=0,expires=2**63-1,drift=0)
            marker=lambda n:dict(original_ns=n,clock_proof=proof)
            markers=dict(release=marker(row['native_received_ns']),stop_motion_start=marker(row['native_received_ns']),b_pressed=marker(row['native_received_ns']))
            checks,detail=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,samples,[row],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(samples),2,3)))
            first=detail['Stop']['first_flag_ns']; owner_receipt=row['received_ns']; ingress_receipt=detail['Stop']['received_ns']; entry=callback_entries[0]
            assert entry <= ingress_receipt <= owner_receipt <= first
            assert owner_receipt-ingress_receipt > 65_000_000
            assert checks['received_Stop_recognition65ms'] is False and first-owner_receipt <= 65_000_000
            assert first-ingress_receipt > 65_000_000
            prior=copy.deepcopy(samples[0]);prior['original_ns']=(ingress_receipt+owner_receipt)//2
            prior['flags']['stop_latched']=False;prior['flags']['owner_support_enabled']=False
            prior['authority'][0]['mode']='pursuit'
            prior_checks,_=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,[prior,*samples],[row],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(samples)+1,2,3)))
            assert prior_checks['received_Stop_recognition65ms'] is False
            assert prior_checks['no_pursuit_after_Stop'] and prior_checks['Stop_support_retained']
            wrong=[copy.deepcopy(sample) for sample in samples]
            for sample in wrong:sample['context']=(sample['context'][0]+1,*sample['context'][1:])
            unmatched,unmatched_detail=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,wrong,[row],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(wrong),2,3)))
            assert unmatched['received_Stop_recognition65ms'] is False and unmatched_detail['Stop']['first_flag_ns'] is None
            reset_hold=copy.deepcopy(row);reset_hold['ack']['reason']='b_state_applied'
            rejected,why=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,samples,[reset_hold],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(samples),2,3)))
            assert rejected['received_Stop_recognition65ms'] is None and why['Stop_unavailable']=='no_accepted_stop'
            missing=dict(row);missing.pop('native_received_ns')
            unknown,why=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,samples,[missing],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(samples),2,3)))
            assert unknown['received_Stop_recognition65ms'] is None and why['Stop_unavailable']=='native_receipt_missing_or_invalid'
            early=[copy.deepcopy(sample) for sample in samples]
            for i,sample in enumerate(early):
                sample['original_ns']=ingress_receipt+1_000_000+i
                sample['flags']['stop_latched']=False
            short,details=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,early,[row],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(early),2,3)))
            assert short['received_Stop_recognition65ms'] is None and details['Stop']['first_flag_ns'] is None
            print('callback_entry_ns',entry,'ingress_enqueue_sample_ns',ingress_receipt,'owner_dispatch_sample_ns',owner_receipt,'first_recorded_stop_flag_ns',first)
            print('enqueue_to_owner_ns',owner_receipt-ingress_receipt,'enqueue_to_first_flag_ns',first-ingress_receipt,'owner_to_first_flag_ns',first-owner_receipt,'selected_reader_pass',checks['received_Stop_recognition65ms'])
        finally:
            thread.join(2)


def test_pending_stop_precedes_first_native_pursuit(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE), workers=False) as rt:
        f=initial(rt)
        t=LoopbackTransport.__new__(LoopbackTransport); t.control_poll_limit=32; t.control_handoff_capacity=64
        t.channels={n:Queue() for n in ('status','received_stop','received_actions','received_acks','received_left','received_right','capture','decoded')}
        t.take_browser_clock_receipt=lambda:(_ for _ in ()).throw(Empty()); t.offer_dispatch_ack=lambda a:True
        route=NativeRoute.__new__(NativeRoute); route.runtime=rt; route.transport=t; route.closed=False; route.health_fault=None
        route.control_handoff_capacity=64; route.control_events=[]; route.counts=defaultdict(int); route.next_capture_ns=float('inf')
        route.sync_revision=lambda:None; route._child_fault=lambda:None; route.record=lambda x:None; route.render=NS(status=lambda:[])
        bridge=BrowserActions.__new__(BrowserActions); bridge.closed=False; bridge.runtime=rt; bridge.dispatcher=f.dispatch
        bridge.route=route; bridge.proof=f.proof; bridge.counts=defaultdict(int); bridge.rows=[]; bridge._body_owner=True; bridge._reset_blockers=False
        rejected=[]; trace=NS(record_received=lambda *a,**k:None)
        ingress=NativeControlIngress(t.channels,defaultdict(int),rejected.append,trace,None)
        entered=threading.Event(); queued=threading.Event(); producer_result=[]; callback_entries=[]; elapsed=[]
        stamp=replace(rt.supervisor.stamp('left'),grab_generation=0)
        def producer():
            assert entered.wait(2)
            now=time.monotonic_ns(); action=WireAction('b','stop-during-enable','sim','operator','global',stamp,1,now,'xr',pressed=True,edge_generation=0,edge_source_ns=now)
            entry=time.monotonic_ns(); callback_entries.append(entry)
            producer_result.append(ingress.operator(encode_action(action),'teleop.stop.v1','operator',route=SDK,entry_ns=entry))
            queued.set()
        thread=threading.Thread(target=producer); thread.start(); rearm=rt.native.rearm_at_rest
        def delayed(*args,**kwargs):
            entered.set(); assert queued.wait(2); start=time.monotonic_ns(); result=rearm(*args,**kwargs); elapsed.append(time.monotonic_ns()-start); return result
        monkeypatch.setattr(rt.native,'rearm_at_rest',delayed)
        try:
            f.health(); print('pre_enable',rt.supervisor.enable_ready(time.monotonic_ns()),rt.actions._operation_eligible(time.monotonic_ns()),rt.at_rest(time.monotonic_ns()), rt.collision_result, rt.faults, flush=True); ack=f.state('y',True); print('enable_reason',ack.reason,rt.operations.reason,list(rt.events)[-3:],flush=True); assert ack.accepted, ack
            thread.join(2); assert not thread.is_alive() and producer_result==[True] and not rejected
            rec=Recorder(); sink=StreamMinimalPhysics(rt,rec)
            def pump(_):
                packets,_=route.poll(time.monotonic_ns(),actions_only=True); bridge.pump(packets)
            run=rt.native.driver.run; observed=[]
            def checked_run(*a,**kw):
                observed.append(rt.supervisor.stop_latched); return run(*a,**kw)
            monkeypatch.setattr(rt.native.driver,'run',checked_run)
            rt.step(sink=sink.record,health_ingress=pump)
            row=next(r for r in bridge.rows if r['kind']=='action'); assert row['ack']['accepted'] and rt.supervisor.stop_latched and observed==[True]
            samples=[decode(data) for name,data in rec.rows if name=='complete-body-physics-substeps']
            assert len(samples)==20
            proof=dict(epoch='xr',lower=0,upper=0,established=0,expires=2**63-1,drift=0)
            marker=lambda n:dict(original_ns=n,clock_proof=proof)
            markers=dict(release=marker(row['native_received_ns']),stop_motion_start=marker(row['native_received_ns']),b_pressed=marker(row['native_received_ns']))
            checks,detail=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,samples,[row],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(samples),2,3)))
            first=detail['Stop']['first_flag_ns']; owner_receipt=row['received_ns']; ingress_receipt=detail['Stop']['received_ns']; entry=callback_entries[0]
            assert entry <= ingress_receipt <= owner_receipt <= first
            assert elapsed and elapsed[0]>0
            assert all(a['mode']!='pursuit' for r in samples for a in r['authority'])
            assert first-ingress_receipt >= 0
            missing=dict(row);missing.pop('native_received_ns')
            unknown,why=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,samples,[missing],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(samples),2,3)))
            assert unknown['received_Stop_recognition65ms'] is None and why['Stop_unavailable']=='native_receipt_missing_or_invalid'
            print('rearm_work_ns',elapsed[0],'callback_entry_ns',entry,'ingress_enqueue_sample_ns',ingress_receipt,'owner_dispatch_sample_ns',owner_receipt,'first_recorded_stop_flag_ns',first)
            print('enqueue_to_owner_ns',owner_receipt-ingress_receipt,'enqueue_to_first_flag_ns',first-ingress_receipt,'owner_to_first_flag_ns',first-owner_receipt,'selected_reader_pass',checks['received_Stop_recognition65ms'])
        finally:
            thread.join(2)


def test_check_status_preserves_unknown_as_incomplete():
    assert qualify_record.check_status({'stop':None,'other':True})=='Incomplete'
    assert qualify_record.check_status({'stop':None,'other':False})=='Fail'
    assert qualify_record.check_status({'stop':True})=='Pass'
