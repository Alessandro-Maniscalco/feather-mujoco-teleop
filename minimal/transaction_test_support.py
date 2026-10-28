"""Portable fixtures for local owner transaction regression tests."""
from pathlib import Path
from collections import defaultdict
from dataclasses import replace
from queue import Queue, Empty
from types import SimpleNamespace as NS
import os,time
import numpy as np
import pytest
from runtime import MinimalRuntime,configuration
from demo import Fixture
from collision import CollisionResult
from browser_actions import BrowserActions
from records import StreamMinimalPhysics
from native_route import NativeRoute
from teleop_v2.loopback import LoopbackTransport
from teleop_v2.owned_control import NativeControlIngress,SDK
from teleop_v2.actions import DirectSelectionWitness,WireAction,encode_action
from teleop_v2.body_physics_record import decode
import qualify_record,rhoda_readback
CANDIDATE=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',str(Path(__file__).resolve().parent.parent/'neck-follow/candidate')))
HAZARD=CollisionResult(False,'collision_threshold','measured',(1,2),-.001)

@pytest.fixture
def rig():
    rt=MinimalRuntime(configuration(CANDIDATE),workers=False);f=Fixture(rt)
    for _ in range(6):
        started=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-started)))
    assert not rt.faults and not rt.plant.support_enabled
    assert f.state("y",False).accepted
    ack=f.state("y",True);assert ack.accepted and ack.reason=="enable_acknowledged",ack
    f.state("y",False);f.health();assert f.action("calibrate").accepted;f.health();assert f.state("y",False).accepted
    try:yield rt,f
    finally:rt.close()


def initial(rt):
 f=Fixture(rt)
 for _ in range(6):
  tick=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-tick)))
 f.health();assert f.state('y',False).accepted
 return f


def prepare_recovery(rt,f,m):
 m.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
 rt._collision_hold(HAZARD,time.monotonic_ns());assert f.state('b',True).accepted
 f.health();f.state('y',True);rt._fence(time.monotonic_ns())
 for side in ('left','right'):f.state('release',False,side)
 f.state('y',False)
 def cycle(held=False):
  tick=time.monotonic();f.health()
  if held:assert f.state('b',True).accepted
  rt.step();time.sleep(max(0,.04-(time.monotonic()-tick)))
 until=time.monotonic()+2
 while not rt.at_rest(time.monotonic_ns()) and time.monotonic()<until:cycle()
 assert rt.at_rest(time.monotonic_ns()) and not rt.faults
 old=rt.native;assert f.state('b',False).accepted;cycle();assert f.state('b',True).accepted
 until=time.monotonic()+2.05
 while time.monotonic()<until:cycle(True)
 f.health();reset=f.state('b',False);assert reset.accepted and reset.reason=='reset_acknowledged'
 f.health();assert f.state('y',False).accepted;assert f.state('y',True).accepted
 assert f.state('grip',True,'left').accepted;edge=f.states[('grip','left')]
 point=rt.last_observation.wrists['left'][0]
 return old,DirectSelectionWitness(edge[1],edge[2],tuple(point))


class Recorder:
 def __init__(self):self.rows=[]
 def stream(self,name,metadata):return name
 def offer(self,stream,data):self.rows.append((stream,data));return True


def check_reader(rt,f):
 t=LoopbackTransport.__new__(LoopbackTransport);t.control_poll_limit=32;t.control_handoff_capacity=64
 t.channels={n:Queue() for n in ('status','received_stop','received_actions','received_acks','received_left','received_right','capture','decoded')}
 t.take_browser_clock_receipt=lambda:(_ for _ in ()).throw(Empty());acks=[]
 t.offer_dispatch_ack=lambda a:acks.append(a) or True
 route=NativeRoute.__new__(NativeRoute);route.runtime=rt;route.transport=t;route.closed=False;route.health_fault=None
 route.control_handoff_capacity=64;route.control_events=[];route.counts=defaultdict(int);route.next_capture_ns=float('inf')
 route.sync_revision=lambda:None;route._child_fault=lambda:None;route.record=lambda x:None;route.render=NS(status=lambda:[])
 browser=BrowserActions.__new__(BrowserActions);browser.closed=False;browser.runtime=rt;browser.dispatcher=f.dispatch
 browser.route=route;browser.proof=f.proof;browser.counts=defaultdict(int);browser.rows=[];browser._body_owner=True;browser._reset_blockers=False
 ingress=NativeControlIngress(t.channels,defaultdict(int),lambda why:(_ for _ in ()).throw(AssertionError(why)),NS(record_received=lambda *a,**kw:None),None)
 now=time.monotonic_ns();stamp=replace(rt.supervisor.stamp('left'),grab_generation=0)
 state=f.states.get(('b','global'));edge=0 if state is None else state[1]+int(not state[0]);seq=f.seq.get(('b','global'),0)+1
 action=WireAction('b','actual-priority-stop','sim','operator','global',stamp,seq,now,'xr',pressed=True,edge_generation=edge,edge_source_ns=now)
 assert ingress.operator(encode_action(action),'teleop.stop.v1','operator',route=SDK)
 packets,_=route.poll(time.monotonic_ns(),actions_only=True);browser.pump(packets)
 row=next(r for r in browser.rows if r['kind']=='action')
 assert row['ack']['accepted'] and row['ack']['action_id']=='actual-priority-stop'
 assert row['native_received_ns']<=row['received_ns'] and rt.supervisor.stop_latched
 recorder=Recorder();sink=StreamMinimalPhysics(rt,recorder);rt.step(sink=sink.record)
 assert sink.count==20 and sink.drops==0
 samples=[decode(data) for name,data in recorder.rows if name=='complete-body-physics-substeps']
 assert len(samples)==20 and all(s['operation']['phase']=='supported_hold' for s in samples)
 proof=dict(epoch='xr',lower=0,upper=0,established=0,expires=2**63-1,drift=0)
 marker=lambda ts:dict(original_ns=ts,clock_proof=proof)
 markers=dict(release=marker(row['native_received_ns']),stop_motion_start=marker(row['native_received_ns']),b_pressed=marker(now))
 checks,detail=rhoda_readback.lifecycle_current(qualify_record.lifecycle_checks,samples,[row],[],markers,rt.plant,rt.body_profile,rt.dynamics,np.zeros((len(samples),2,3)))
 assert checks['moving_Stop_original_received'] and checks['no_pursuit_after_Stop']
 assert detail['Stop']['received_ns']==row['native_received_ns']
 print('native_received_ns',row['native_received_ns'],'reader_stop_boundary_ns',detail['Stop']['received_ns'],'samples',len(samples),'no_pursuit',checks['no_pursuit_after_Stop'])


def observe(rt):
 old=rt.native;ctx=old.driver.ctx
 recorder=Recorder();sink=StreamMinimalPhysics(rt,recorder)
 started=time.monotonic_ns()
 for _ in range(26):
  tick=time.monotonic();rt.step(sink=sink.record)
  time.sleep(max(0,.04-(time.monotonic()-tick)))
 ended=time.monotonic_ns()
 samples=[decode(raw) for name,raw in recorder.rows if name=='complete-body-physics-substeps']
 assert len(samples)==520 and sink.drops==0 and rt.native is old and old.driver.ctx==ctx
 assert all(r['flags']['acquired_support_enabled'] and r['flags']['owner_support_enabled'] for r in samples)
 assert all(not r['flags']['operator_enabled'] and all(a['mode']!='pursuit' for a in r['authority']) for r in samples)
 body=np.array([r['body_measured'] for r in samples]);wheels=np.array([r['wheel_measured'] for r in samples]);qvel=np.array([r['qvel'] for r in samples]);qacc=np.array([r['qacc'] for r in samples]);sim=np.array([r['simulation_time_s'] for r in samples]);original=np.array([r['original_ns'] for r in samples]);phase={r['operation']['phase'] for r in samples}
 tail=sim>=sim[-1]-.12
 assert sim[tail][-1]-sim[tail][0]>=.1
 body_ref=np.array([r['body_reference'] for r in samples]);wheel_ref=np.array([r['wheel_reference'] for r in samples])
 assert np.max(abs(body_ref[tail,1:3,:]))<=1e-9 and np.max(abs(wheel_ref[tail,1:3,:]))<=1e-9
 assert sim[-1]-sim[0]>.9 and ended-started>=900_000_000 and original[-1]>original[0]
 # This only describes the stationary fixture; it is not a bound on other states.
 assert np.max(abs(body[tail,1,:]))<=.002 and np.max(abs(body[tail,2,:]))<=.2
 assert np.max(abs(wheels[tail,1,:]))<=.002 and np.max(abs(wheels[tail,2,:]))<=.2
 assert np.max(abs(qvel[tail,:6]))<=.002 and np.max(abs(qacc[tail,:6]))<=.2
 print('hold_observation',dict(samples=len(samples),wall_s=(ended-started)/1e9,simulation_s=sim[-1]-sim[0],phases=sorted(phase),max_body_velocity=float(np.max(abs(body[:,1,:]))),max_body_acceleration=float(np.max(abs(body[:,2,:]))),max_wheel_velocity=float(np.max(abs(wheels[:,1,:]))),max_root_velocity=float(np.max(abs(qvel[:,:6]))),max_body_position_delta=float(np.max(abs(body[:,0,:]-body[0,0,:]))),max_root_position_delta=float(np.max(abs(np.array([r['qpos'][:3] for r in samples])-samples[0]['qpos'][:3]))),tail_100ms_stationary=True))

