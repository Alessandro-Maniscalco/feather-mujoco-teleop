"""Completed release arming; exact V5 wire/source and active minimal dispatcher.

Virtual stationary feedback/support only; no owner, plant or native construction.
"""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import ast,importlib.util,json,sys
import pytest
from teleop_v2.y_gesture import YGesture,COMPLETED_RELEASE_POLICY
from teleop_v2.actions import ActionDispatcher,decode_action,encode_action
from teleop_v2.domain import Supervisor,SourceTime,Observation,FrameReference,PresentedFrame,INPUT_LIFETIME_NS
from teleop_v2.transport import ClockProof
from teleop_v2.model import SimulationProfile
from test_y_gesture import AcquiredY
from test_enable_actions import OperationRig
ROOT=Path(__file__).resolve().parents[1]
CLOUD=ROOT/"profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json"
F=json.loads((Path(__file__).parent/"fixtures/v5-y-release-arming.json").read_text())
YS=[r for r in F["rows"]if decode_action(bytes.fromhex(r["raw_hex"])).action_type=="y"]
def proof(now):return ClockProof(**max((p for p in F["proofs"]if p["received_ns"]<=now),key=lambda p:p["received_ns"])["proof"])
def send_y(g,r,now,*,context=("authority",0),eligible=True,continuous=True):
 w=decode_action(bytes.fromhex(r["raw_hex"]));cp=proof(r["received_ns"])
 return g.update(pressed=w.pressed,edge_generation=w.edge_generation,edge=cp.map(w.edge_source_ns,r["received_ns"]),source=cp.map(w.source_time_ns,r["received_ns"]),now_ns=now,context=context,enabled=False,eligible=eligible,continuous=continuous)

@pytest.mark.parametrize("selected",[False,True])
@pytest.mark.parametrize("expiry_tick",[False,True])
def test_exact_v5_original_press_after_release_expiry(selected,expiry_tick):
 g=YGesture(release_policy=COMPLETED_RELEASE_POLICY if selected else None);old,new=YS
 assert send_y(g,old,old["received_ns"])is None and g.released
 source=proof(old["received_ns"]).map(decode_action(bytes.fromhex(old["raw_hex"])).source_time_ns,old["received_ns"])
 if expiry_tick:g.tick(source.earliest_ns+INPUT_LIFETIME_NS,context=("authority",0),eligible=True)
 request=send_y(g,new,new["received_ns"])
 assert (request.kind if request else None)==("enable"if selected else None)
 assert request is None or request.source_original_ns==1743099999
 assert g.released is False

@pytest.mark.parametrize("fault",["context","ineligible","discontinuity","explicit_cancel","source_expired","replayed_source"])
def test_retained_release_cannot_override_current_fences(fault):
 old,new=YS;g=YGesture(release_policy=COMPLETED_RELEASE_POLICY);send_y(g,old,old["received_ns"]);kw={};now=new["received_ns"]
 if fault=="context":kw["context"]=("authority",1)
 if fault=="ineligible":kw["eligible"]=False
 if fault=="discontinuity":kw["continuous"]=False
 if fault=="explicit_cancel":g.cancel()
 if fault=="source_expired":now+=30_000_000
 if fault=="replayed_source":new=old
 assert send_y(g,new,now,**kw)is None


def selected_rig():
 r=OperationRig();r.dispatcher=ActionDispatcher(r.s,select=lambda*a:None,operation_handler=r.operation,y_release_policy=COMPLETED_RELEASE_POLICY,ingress_policy="complete_owned_ingress_before_expiry_v1");r.heartbeat_inputs();r.state("y",False);return r

@pytest.mark.parametrize("fault",["focus","tracking_left","tracking_right","health","clock","grip_left","grip_right","stop","reset","session","config","model","scene","calibration","grip_gap_left","grip_gap_right"])
def test_selected_dispatcher_completed_release_loss_fences_survive_restoration(fault):
 r=selected_rig();now=r.now
 with r.dispatcher.ingress_batch(lambda:r.now):
  if fault in("focus","health","clock"):
   name={"focus":"focused","health":"healthy","clock":"clock_valid"}[fault];r.s.set_health(now,**{name:False});r.s.set_health(now,**{name:True})
  elif fault.startswith("tracking_"):
   side=fault.split("_")[1];r.s.set_tracking(side,False,now);r.s.set_tracking(side,True,now)
  elif fault.startswith("grip_gap_"):
   side=fault.split("_")[2];before=r.dispatcher.y_gesture.released;assert before
   old=r.states[("grip",side)];r.now+=1;assert r.send(r.action("release",side,pressed=False,edge_generation=old[1]+2,edge_source_ns=r.now)).accepted
   r.states[("grip",side)]=(False,old[1]+2,r.now)
  elif fault.startswith("grip_"):
   side=fault.split("_")[1];r.s.grip(side,True,"operator",r.s.session_epoch,now);r.s.grip(side,False,"operator",r.s.session_epoch,now)
  elif fault=="stop":r.s.stop("B","operator",r.s.session_epoch,now)
  elif fault=="reset":r.s._reset_serial+=1
  elif fault=="session":r.s.session_epoch+="-new"
  elif fault=="calibration":r.s.calibration_revision+=1
  elif fault=="scene":r.s.scene_revision+=1
  elif fault=="config":r.s.config_hash+="-new"
  elif fault=="model":r.s.model_hash+="-new"
 r.refresh(r.now+1_000_000);r.rest();r.heartbeat_inputs();r.state("y",True)
 assert not r.requests and not r.s.operator_enabled

@pytest.mark.parametrize("selected",[False,True])
def test_same_authority_ordinary_y_expiry_only_does_not_renew_live_sample(selected):
 r=selected_rig()
 if not selected:r.dispatcher.y_gesture.release_policy=None
 old=r.dispatcher._leases["y:global"].source;start=r.now
 # Keep independent physical health current while Y alone expires.
 for delta in(100,200,300):
  r.refresh(start+delta*1_000_000);r.rest();r.heartbeat_inputs();r.dispatcher.tick(r.now)
 assert r.dispatcher._leases["y:global"].source is old
 assert r.dispatcher._fresh_state("y:global",False,r.now)is False
 ack=r.state("y",True)
 assert ack.reason==("enable_acknowledged"if selected else"y_disabled")
 assert len(r.requests)==int(selected)

@pytest.mark.parametrize("expiry_tick",[False,True])
def test_selected_pressed_hold_still_expires_at_original200ms(expiry_tick):
 f=AcquiredY(True);f.gesture=YGesture(release_policy=COMPLETED_RELEASE_POLICY);f.sample();f.sample(pressed=True)
 old=f.gesture.last["source"]
 if expiry_tick:f.gesture.tick(old.earliest_ns+INPUT_LIFETIME_NS,context=f.context,eligible=True)
 assert f.sample(advance_ms=200)is None
 for _ in range(70):assert f.sample()is None
 assert f.gesture.mode is None and not f.gesture.released


def active_module(monkeypatch):
 minimal=next(p/"minimal"for p in ROOT.parents if(p/"minimal/runtime.py").is_file());monkeypatch.syspath_prepend(str(minimal))
 spec=importlib.util.spec_from_file_location("completed_y_active_minimal",minimal/"runtime.py");m=importlib.util.module_from_spec(spec);monkeypatch.setitem(sys.modules,spec.name,m);spec.loader.exec_module(m)
 def forbidden(*a,**k):raise AssertionError("no runtime/native construction")
 monkeypatch.setattr(m.MinimalRuntime,"__init__",forbidden);monkeypatch.setattr(m,"prepare_native_execution",forbidden)
 return m

@pytest.mark.parametrize("selected",[False,True])
def test_exact_v5_through_real_active_minimal_dispatcher(monkeypatch,selected):
 m=active_module(monkeypatch);assert m.MinimalRuntime.__bases__==(object,)
 raw=dict(SimulationProfile.load(CLOUD).raw)
 if not selected:
  raw.pop("y_release_policy");raw.pop("y_hold_policy",None)
 first=decode_action(bytes.fromhex(F["rows"][0]["raw_hex"]));now=F["rows"][0]["received_ns"]-1;captures={}
 s=Supervisor(robot_id=first.robot_id,config_hash=first.stamp.config_hash,model_hash=first.stamp.model_hash,source_clock_epoch=first.clock_epoch,plant_clock_epoch="virtual",resolve_capture=captures.get,require_enable=True)
 assert s.connect(first.participant_id,first.stamp.session_epoch,now,authenticated=True)
 runtime=m.MinimalRuntime.__new__(m.MinimalRuntime);runtime.actions=None;runtime.supervisor=s;runtime.profile=NS(raw=raw);runtime.head=NS(accept=lambda*a:False);runtime.collision_recovery=False;runtime.collision_hold=None;runtime.plant=NS(support_enabled=False)
 d=runtime.dispatcher(lambda*a:None)
 assert d.y_gesture.release_policy==(COMPLETED_RELEASE_POLICY if selected else None)
 assert d.operation_handler.__func__ is m.MinimalRuntime.request_operation
 operations,_=stationary_operations(s);runtime.plant=operations.plant;requests=[]
 def support(req,now):
  requests.append(req)
  assert len(req.context)==7 and req.context==operations.context()
  continuity=tuple(d._cursors[k].edge_generation for k in("focus:global","tracking:left","tracking:right"))
  return operations.request(req,now,eligible=d._operation_eligible(now),continuity=continuity)
 # Active dispatcher/recognizer AND real operation consumer execute. Only
 # stationary measurements and actuator support/freeze are virtual.
 d.operation_handler=support;sequence=0;acks=[]
 for n in(15,16):
  group=[r for r in F["rows"]if decode_action(bytes.fromhex(r["raw_hex"])).sequence==n];now=group[0]["received_ns"];sequence+=1
  source=SourceTime("virtual",now,now,now+1_000_000_000)
  for side in s.channels:
   assert s.observe(Observation(side,sequence,(source,)*3,(0.,0.),(0.,0.),(0.,0.)),now);assert s.mark_rest(side,sequence,now,braking_reference_complete=True)
  ref=FrameReference("virtual",sequence,"virtual");captures[ref]=source;assert s.present(PresentedFrame(ref,now,now+1_000_000_000),first.participant_id,s.session_epoch,now)
  with d.ingress_batch(lambda:group[-1]["received_ns"]+1):
   for r in group:
    ack=d.dispatch(bytes.fromhex(r["raw_hex"]),r["received_ns"],authenticated_participant=first.participant_id,proof=proof(r["received_ns"]));assert ack.accepted;acks.append(ack)
 assert acks[-1].reason==("enable_acknowledged"if selected else"y_disabled")
 assert s.operator_enabled is selected and len(requests)==int(selected)
 assert not s.calibrated and all(not c.grabbed and c.latest is None and c.anchor is None for c in s.channels.values())
 assert INPUT_LIFETIME_NS==200_000_000

@pytest.mark.parametrize("value",[None,True,"unknown"])
def test_profile_rejects_nonexact_policy(tmp_path,value):
 raw=json.loads(CLOUD.read_text());raw["y_release_policy"]=value;p=tmp_path/"bad.json";p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match="completed_y_release"):SimulationProfile.load(p)

def test_policy_constructor_and_profile_scope_are_explicit():
 assert YGesture().release_policy is None
 for invalid in(True,"unknown"):
  with pytest.raises(ValueError):YGesture(release_policy=invalid)
 r=OperationRig()
 with pytest.raises(ValueError):ActionDispatcher(r.s,select=lambda*a:None,y_release_policy="unknown")
 from test_actions import ActionRig
 with pytest.raises(ValueError):ActionDispatcher(ActionRig().s,select=lambda*a:None,y_release_policy=COMPLETED_RELEASE_POLICY)
 selected=[]
 for p in(ROOT/"profiles").glob("*.json"):
  if json.loads(p.read_text()).get("y_release_policy")is not None:selected.append(p.name)
 assert selected==[CLOUD.name]
 # The active constructor retains its exact existing Supervisor wiring; this
 # policy belongs to the real dispatcher constructor, tested above without plant.
 minimal=next(p/"minimal/runtime.py"for p in ROOT.parents if(p/"minimal/runtime.py").is_file());tree=ast.parse(minimal.read_text());cls=next(n for n in tree.body if isinstance(n,ast.ClassDef)and n.name=="MinimalRuntime");method=next(n for n in cls.body if isinstance(n,ast.FunctionDef)and n.name=="dispatcher");call=next(n for n in ast.walk(method)if isinstance(n,ast.Call)and isinstance(n.func,ast.Name)and n.func.id=="ActionDispatcher");kw=next(k.value for k in call.keywords if k.arg=="y_release_policy")
 assert eval(compile(ast.Expression(kw),str(minimal),"eval"),{"self":NS(profile=SimulationProfile.load(CLOUD))})==COMPLETED_RELEASE_POLICY

@pytest.mark.parametrize("name",["test_held_startup_and_reconnect_never_enable","test_enable_press_cannot_later_disable_and_release_never_enables","test_threshold_uses_original_hold_and_owner_elapsed","test_clock_uncertainty_cannot_early_complete_hold","test_interrupted_health_or_short_hold_requires_fresh_press","test_exact_200ms_gap_cancels_continuity","test_tick_expiry_cannot_finish_an_old_hold","test_skipped_press_edge_cannot_enable","test_late_held_sample_does_not_prove_observed_three_seconds","test_regressing_owner_time_is_rejected"])
def test_selected_policy_preserves_existing_held_gesture_contract(monkeypatch,name):
 import test_y_gesture as legacy
 monkeypatch.setattr(legacy,"YGesture",lambda:YGesture(release_policy=COMPLETED_RELEASE_POLICY))
 getattr(legacy.GestureContract(),name)()


def test_active_held_recovery_source_keeps_original200ms_boundary(monkeypatch):
 m=active_module(monkeypatch);r=selected_rig();r.refresh(r.now+1_000_000);r.rest();r.heartbeat_inputs();assert r.state("y",True).reason=="enable_acknowledged"
 runtime=m.MinimalRuntime.__new__(m.MinimalRuntime);runtime.actions=r.dispatcher;runtime.supervisor=r.s;runtime.collision_recovery=True
 runtime._recovery_context=lambda:("same",);runtime.recovery_context=("same",);runtime._continuity=lambda:(0,0,0);runtime.recovery_continuity=(0,0,0)
 lease=r.dispatcher._leases["y:global"];runtime.recovery_y_edge=(lease.edge_generation,lease.edge_source_ns);deadline=lease.source.earliest_ns+INPUT_LIFETIME_NS
 assert runtime._recovery_y_source(deadline-1)is lease.source
 assert runtime._recovery_y_source(deadline)is None
 assert runtime._recovery_y_source(deadline+1)is None
 assert r.dispatcher._leases["y:global"].source is lease.source


def stationary_operations(supervisor):
 import numpy as np
 from teleop_v2.body_operations import BodyOperations
 from teleop_v2.body_plant import BodyPlant
 p=BodyPlant.__new__(BodyPlant);p.model=NS(identity=supervisor.model_hash);p.support_enabled=False
 p.data=NS(qpos=np.zeros(23));p.body_qids=np.arange(20);p.wheel_qids=np.arange(20,23);support=[]
 def enable():p.support_enabled=True;support.append("enabled");return True
 p.enable_support=enable;p.freeze_supported_hold=lambda:True
 return BodyOperations(supervisor,p),support


def real_operation_rig():
 """Real BodyOperations interface; constructor-free stationary support fixture.

 BodyPlant type is exact, but no model, MuJoCo data, native executor or owner is
 constructed. Only actuator support/freeze are virtual; request/context/gates and
 Supervisor transitions execute production code.
 """
 r=selected_rig();operations,support=stationary_operations(r.s);requests=[]
 def deliver(request,now):
  before=operations.context();assert len(before)==len(request.context)==7 and request.context==before
  assert len(r.dispatcher.y_gesture.context)==9
  eligible=r.dispatcher._operation_eligible(now)
  continuity=tuple(r.dispatcher._cursors[k].edge_generation for k in("focus:global","tracking:left","tracking:right"))
  # Reproduce V1 interface failure against the REAL consumer before delivery.
  broken=replace(request,context=r.dispatcher.y_gesture.context)
  assert not operations.request(broken,now,eligible=eligible,continuity=continuity)
  accepted=operations.request(request,now,eligible=eligible,continuity=continuity)
  requests.append((request,accepted));return accepted
 r.dispatcher.operation_handler=deliver
 return r,operations,requests,support


def test_completed_release_enable_and_three_second_park_use_real_operation_context():
 from teleop_v2.body_operations import PARK_MAX_NS
 r,operations,requests,support=real_operation_rig();old=r.dispatcher._leases["y:global"].source;start=r.now
 # Only completed Y release expires; independent health remains genuinely fresh.
 for delta in(100,200,300):
  r.refresh(start+delta*1_000_000);r.rest();r.heartbeat_inputs();r.dispatcher.tick(r.now)
 assert not r.dispatcher._fresh_state("y:global",False,r.now)
 assert r.dispatcher._leases["y:global"].source is old
 ack=r.state("y",True);assert ack.reason=="enable_acknowledged" and ack.accepted
 assert operations.phase=="enabled" and r.s.operator_enabled and support==["enabled"]
 assert [q.kind for q,accepted in requests if accepted]==["enable"]
 r.pulse(False);r.pulse(True)
 for _ in range(59):assert r.pulse(True).reason=="y_enabled"
 ack=r.pulse(True);assert ack.reason=="disable_requested" and ack.accepted
 assert operations.parking and not r.s.operator_enabled and operations.plant.support_enabled
 assert [q.kind for q,accepted in requests if accepted]==["enable","disable"]
 assert operations.operation.deadline_ns-operations.operation.admitted_ns==PARK_MAX_NS
 assert requests[-1][0].source_original_ns-requests[-1][0].edge_original_ns==3_000_000_000
 assert len(operations.operation.request.context)==7
 assert not r.s.calibrated and all(not c.grabbed and c.latest is None for c in r.s.channels.values())


def test_real_operation_consumer_does_not_revive_after_transient_loss():
 r,operations,requests,support=real_operation_rig();r.pulse(True);assert operations.phase=="enabled"
 r.pulse(False)
 with r.dispatcher.ingress_batch(lambda:r.now):
  r.now+=1;assert r.state("focus",False).accepted
  r.now+=1;assert r.state("focus",True).accepted
 # Restored health and held-Y traffic cannot resurrect completed release arming.
 for _ in range(65):assert r.pulse(True).reason=="y_enabled"
 assert operations.phase=="enabled" and [q.kind for q,_ in requests]==["enable"]
 r.pulse(False);r.pulse(True)
 for _ in range(60):ack=r.pulse(True)
 assert ack.reason=="disable_requested" and operations.parking
 assert [q.kind for q,_ in requests]==["enable","disable"]
