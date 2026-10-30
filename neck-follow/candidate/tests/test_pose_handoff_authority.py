"""Original R15 first-loss replay and bounded same-handoff authority fences."""
from dataclasses import replace
from pathlib import Path
import json,hashlib
import pytest
from teleop_v2.actions import ActionDispatcher,_Cursor,decode_action
from teleop_v2.domain import Supervisor,SourceTime,Observation,PresentedFrame,FrameReference
from teleop_v2.mapping import Pose
from teleop_v2.transport import ClockProof,decode_intent,to_domain_intent
FIX=Path(__file__).parent/"fixtures/r15-first-authority-loss-v1.json"

def original_seed(*,selected=True):
 f=json.loads(FIX.read_text());first=f["previous_witnesses"]["left"];wire=decode_intent(bytes.fromhex(first["original"]["raw_hex"]));at=f["batch_started_ns"]-150_000_000
 captures={}
 def lookup(ref):return captures.get(ref.frame_id)
 s=Supervisor(robot_id=wire.robot_id,config_hash=wire.config_hash,model_hash=wire.model_hash,source_clock_epoch=wire.clock_epoch,plant_clock_epoch="plant",resolve_capture=lookup,require_enable=True,presentation_policy="admitted_intent_witness_v1",execution_video_policy="current_display_after_admission_v1")
 assert s.connect(wire.participant_id,wire.session_epoch,at,authenticated=True)
 for c in f["captures"]:captures[c["frame_id"]]=SourceTime("plant",c["capture_ns"],c["capture_ns"],(1<<63)-1,c["capture_ns"])
 def observe(now):
  for n,c in s.channels.items():
   seq=1 if c.observation is None else c.observation.sequence+1
   st=SourceTime("plant",now,now,(1<<63)-1,now)
   assert s.observe(Observation(n,seq,(st,)*3,(0.,)*7,(0.,)*7,(0.,)*7),now)
 observe(at)
 for n in s.channels:s.set_tracking(n,True,at);assert s.mark_rest(n,s.channels[n].observation.sequence,at,braking_reference_complete=True)
 i=to_domain_intent(wire,ClockProof(**first["proof"]),first["original"]["received_ns"],expected_robot_id=wire.robot_id,authenticated_participant=wire.participant_id)
 assert s.present(i.presented_frame,wire.participant_id,wire.session_epoch,at)
 s.set_health(at,sticks_neutral=True);assert s.enable_operation(wire.participant_id,wire.session_epoch,at,support_enabled=True);assert s.calibrate(wire.participant_id,wire.session_epoch,at)
 for n in s.channels:
  assert s.grip(n,False,wire.participant_id,wire.session_epoch,at);assert s.grip(n,True,wire.participant_id,wire.session_epoch,at)
  assert s.begin_grab(n,"seed-original-"+n,wire.participant_id,s.stamp(n),Pose((0.,0.,0.),(0.,0.,0.,1.)),s.channels[n].observation.sequence,at,geometry_qualified=True)
 assert [c.generation for c in s.channels.values()]==[3,3]
 d=ActionDispatcher(s,select=lambda *_:None,state_witness_policy="pose_true_edge_generations_v2",ingress_policy="complete_owned_ingress_before_expiry_v1",handoff_witness_policy="overlapping_original_true_edges_v1"if selected else None);d._session()
 for stream,row in f["leases"].items():
  a=decode_action(bytes.fromhex(row["original"]["raw_hex"]));src=ClockProof(**row["proof"]).map(a.source_time_ns,row["original"]["received_ns"])
  stamp=s.stamp(a.channel)if a.channel in s.channels else replace(s.stamp("left"),grab_generation=0)
  d._leases[stream]=d._cursors[stream]=_Cursor(a.sequence,src,a.pressed,a.edge_generation,a.edge_source_ns,stamp)
 for side,row in f["previous_witnesses"].items():
  w=decode_intent(bytes.fromhex(row["original"]["raw_hex"]));it=to_domain_intent(w,ClockProof(**row["proof"]),row["original"]["received_ns"],expected_robot_id=w.robot_id,authenticated_participant=w.participant_id)
  assert s.submit_intent(it,row["original"]["received_ns"])
  edges={k:(d._leases[k].edge_generation,d._leases[k].edge_source_ns)for k in("tracking:"+side,"grip:"+side,"focus:global")};d._intent_state_witnesses[side]=(it,edges,row["original"]["received_ns"])
 last=max(x["original_ns"]for x in f["physics"]if x["context"][-2:]==[3,3]);observe(last);d.tick(last);s.tick(last)
 assert all(c.grabbed for c in s.channels.values())and s.focused
 return f,s,d,observe

def original_replay(*,complete=False):
 f,s,d,observe=original_seed();admitted=[];events=f["events"]
 def actions():
  for row in events:
   x=row["original"]
   if x["kind"]=="action":
    ack=d.dispatch(bytes.fromhex(x["raw_hex"]),x["received_ns"],authenticated_participant="operator",proof=ClockProof(**row["proof"]));assert ack.accepted
 def poses():
  for row in events:
   x=row["original"]
   if x["kind"]!="intent":continue
   w=decode_intent(bytes.fromhex(x["raw_hex"]));it=to_domain_intent(w,ClockProof(**row["proof"]),x["received_ns"],expected_robot_id=s.robot_id,authenticated_participant=s.owner)
   admitted.append(d.submit_bound_intent(it,w.state_binding,x["received_ns"]))
 if complete:
  with d.ingress_batch(lambda:events[-1]["original"]["received_ns"]+1):actions();poses()
 else:
  with d.ingress_batch(lambda:f["batch_finished_ns"]):actions()
  poses()
 return f,s,d,admitted

def test_exact_original_first_loss_is_reproduced_without_source_retiming():
 f,s,d,admitted=original_replay(complete=False)
 assert admitted==[False,False]and not s.focused and [c.generation for c in s.channels.values()]==[4,4]
 assert any(e.reason=="health_lost"for e in s.events)

def test_complete_same_handoff_original925_keeps_exact_grabs_and_freshness():
 f,s,d,admitted=original_replay(complete=True)
 assert admitted==[True,True]and s.focused and [c.generation for c in s.channels.values()]==[3,3]
 assert all(c.latest.sequence==925 and c.latest.source.original==22407000000 for c in s.channels.values())
 assert d._leases["focus:global"].source.original==22260500000
 assert len(d._intent_state_witnesses)==2


@pytest.mark.parametrize("fault",["prior_owner_expiry","stop","release","tracking_false","focus_false","clock_loss","scene","reconnect","old_stamp","changed_edge","expired_source","expired_proof","replay","no_poses","exception"])
def test_original_handoff_cannot_cross_loss_or_restore_fenced_authority(fault):
 f,s,d,observe=original_seed();now=f["batch_started_ns"];answer=[]
 if fault=="prior_owner_expiry":d.tick(now)
 elif fault=="stop":s.stop("actual-stop",s.owner,s.session_epoch,now)
 elif fault=="release":s.grip("left",False,s.owner,s.session_epoch,now)
 elif fault=="tracking_false":s.set_tracking("left",False,now)
 elif fault=="focus_false":s.set_health(now,focused=False)
 elif fault=="clock_loss":s.set_health(now,clock_valid=False)
 elif fault=="scene":s.revise(now,scene_revision=s.scene_revision+1)
 elif fault=="reconnect":
  old=s.session_epoch;s.disconnect(old,now);assert s.connect("operator","new-session",now,authenticated=True)
 try:
  with d.ingress_batch(lambda:f["events"][-1]["original"]["received_ns"]+1):
   if fault=="exception":raise RuntimeError("bounded consumer exception")
   for row in f["events"]:
    x=row["original"]
    if x["kind"]!="intent"or fault=="no_poses":continue
    w=decode_intent(bytes.fromhex(x["raw_hex"]));i=to_domain_intent(w,ClockProof(**row["proof"]),x["received_ns"],expected_robot_id=w.robot_id,authenticated_participant=w.participant_id);binding=w.state_binding
    if fault=="old_stamp":i=replace(i,stamp=replace(i.stamp,calibration_revision=i.stamp.calibration_revision-1))
    if fault=="changed_edge":binding=(binding[0],binding[1]+1,binding[2])
    if fault=="expired_source":i=replace(i,source=replace(i.source,earliest_ns=x["received_ns"]-200_000_000,latest_ns=x["received_ns"]-200_000_000))
    if fault=="expired_proof":i=replace(i,source=replace(i.source,proof_expires_ns=x["received_ns"]-1))
    answer.append(d.submit_bound_intent(i,binding,x["received_ns"]))
    if fault=="replay":assert not d.submit_bound_intent(i,binding,x["received_ns"])
 except RuntimeError:
  assert fault=="exception"
 assert not d._ingress_batch_active
 if fault=="replay":assert answer==[True,True]and all(c.grabbed for c in s.channels.values())
 elif fault in("release","tracking_false"):
  assert answer==[False,True]and not s.channels["left"].grabbed
 else:assert not any(answer)and not all(c.grabbed for c in s.channels.values())

@pytest.mark.parametrize("delta,uncertainty,allowed",[(190_000_000,0,True),(199_999_999,0,True),(200_000_000,0,False),(200_000_001,0,False),(190_000_000,11_000_000,False)])
def test_new_receipt_freshness_cannot_replace_proved_original_interval_overlap(delta,uncertainty,allowed):
 from test_pose_state_witness import setup,binding,submit
 r=setup();d=r.dispatcher;d.ingress_policy="complete_owned_ingress_before_expiry_v1";d.handoff_witness_policy="overlapping_original_true_edges_v1";assert submit(r);prior=r.now
 r.refresh(prior+220_000_000)
 src=SourceTime("xr",prior+delta,prior+delta+uncertainty,r.now+1_000_000_000,prior+delta)
 before=dict(d._leases);cursors=dict(d._cursors)
 with d.ingress_batch(lambda:r.now):accepted=d.submit_bound_intent(r.intent(sequence=2,source=src),binding(r),r.now)
 assert accepted is allowed
 assert all(d._leases[k]is x for k,x in before.items())and all(d._cursors[k]is x for k,x in cursors.items())
 assert r.s.channels["left"].grabbed is allowed


@pytest.mark.parametrize("selected",[False,True])
def test_actual_browser_pump_admits_original_actions_then_both_poses_then_one_expiry(monkeypatch,selected):
 from queue import Empty
 from types import SimpleNamespace
 from teleop_v2.actions import parse_action
 from teleop_v2.transport import ParsedIntent
 import browser_actions
 f,s,d,observe=original_seed(selected=selected);actions=[];packets=[]
 for row in f["events"]:
  x=row["original"];raw=bytes.fromhex(x["raw_hex"])
  if x["kind"]=="action":actions.append(dict(kind="action",data=raw,parsed_action=parse_action(raw),participant_id=s.owner,received_ns=x["native_received_ns"]))
  else:packets.append(dict(kind="intent",data=raw,parsed_intent=ParsedIntent(raw),participant_id=s.owner,received_ns=x["received_ns"]))
 class Transport:
  def take_browser_clock_receipt(self):raise Empty
  def offer_dispatch_ack(self,ack):return True
 owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions);owner.closed=False;owner._body_owner=True;owner._clock_failed=False;owner.proof=ClockProof(**f["events"][-1]["proof"]);owner.rows=[];owner.dispatcher=d
 owner.runtime=SimpleNamespace(supervisor=s,configuration=SimpleNamespace(arm_control_policy="ik_position_v1"));owner.route=SimpleNamespace(transport=Transport(),take_control_events=lambda:actions,sync_revision=lambda:None)
 owner.counts=dict(actions=0,acks=0,ack_offer_losses=0,intents=0,intents_admitted=0,unqualified_clock=0,invalid_history=0)
 times=[f["batch_started_ns"],f["batch_started_ns"],*[x["original"]["received_ns"]for x in f["events"]],f["events"][-1]["original"]["received_ns"]+1,f["events"][-1]["original"]["received_ns"]+2]
 if not selected:times=[f["batch_started_ns"],f["batch_started_ns"],*[x["original"]["received_ns"]for x in f["events"]if x["original"]["kind"]=="action"],f["batch_finished_ns"],f["batch_finished_ns"]+1,*[x["original"]["received_ns"]for x in f["events"]if x["original"]["kind"]=="intent"]]
 clock=iter(times)
 # This replay fixes owner event timestamps, not passive CPU timing.
 monkeypatch.setattr(browser_actions,"_timing_stamp",lambda wall_ns=None:None)
 monkeypatch.setattr(browser_actions.time,"monotonic_ns",lambda:next(clock))
 ticks=[];tick=d.tick
 def ticking(now):ticks.append(now);tick(now)
 monkeypatch.setattr(d,"tick",ticking);owner.pump(packets)
 assert owner.counts["intents_admitted"]==(2 if selected else 0) and len(ticks)==1
 assert [r["kind"]for r in owner.rows]==(["action","action","intent","intent","ingress_batch"]if selected else["action","action","ingress_batch","intent","intent"])
 assert [c.generation for c in s.channels.values()]==([3,3]if selected else[4,4])and s.focused is selected
 assert [r["received_ns"]for r in owner.rows if r["kind"]in("action","intent")]==[x["original"]["received_ns"]for x in f["events"]]
 if selected:assert owner.rows[-1]["finished_ns"]>=owner.rows[-2]["received_ns"]


PROFILE=Path(__file__).resolve().parents[1]/"profiles/normal-teleop-owner40-overlapping-state-handoff-v1-prospective.json"
def test_profile_is_exact_parent_plus_explicit_modifier_only():
 parent=PROFILE.with_name("normal-teleop-owner40-finite-arm-lease-v1-prospective.json")
 assert hashlib.sha256(parent.read_bytes()).hexdigest()=="d06f21c3cbe3872e336c0d953589f207f635e923ae881c1392fdfbed0e355544"
 a=json.loads(parent.read_text());b=json.loads(PROFILE.read_text());assert b.pop("operator_handoff_witness_policy")=="overlapping_original_true_edges_v1"and a==b

@pytest.mark.parametrize("key,value",[("operator_handoff_witness_policy",None),("operator_handoff_witness_policy",True),("operator_handoff_witness_policy","unknown"),("operator_state_witness_policy",None),("operator_ingress_policy",None)])
def test_modifier_rejects_incoherent_selection(tmp_path,key,value):
 from teleop_v2.model import SimulationProfile
 d=json.loads(PROFILE.read_text());d[key]=value;p=tmp_path/"invalid.json";p.write_text(json.dumps(d))
 with pytest.raises(ValueError):SimulationProfile.load(p)

def test_legacy_v2_cannot_use_overlap_even_inside_complete_batch():
 f,s,d,observe=original_seed(selected=False);got=[]
 with d.ingress_batch(lambda:f["events"][-1]["original"]["received_ns"]+1):
  for row in f["events"]:
   x=row["original"]
   if x["kind"]!="intent":continue
   w=decode_intent(bytes.fromhex(x["raw_hex"]));i=to_domain_intent(w,ClockProof(**row["proof"]),x["received_ns"],expected_robot_id=s.robot_id,authenticated_participant=s.owner);got.append(d.submit_bound_intent(i,w.state_binding,x["received_ns"]))
 assert got==[False,False]and not s.focused and [c.generation for c in s.channels.values()]==[4,4]


def test_selected_body_runtime_wires_explicit_dispatcher_policy():
 from test_optional_head_batch import cfg
 from teleop_v2.body_runtime import BodyRuntime
 c=cfg.__wrapped__();c=replace(c,files=((str(PROFILE),hashlib.sha256(PROFILE.read_bytes()).hexdigest()),*c.files[1:]))
 with BodyRuntime(c,workers=False)as r:
  d=r.dispatcher(lambda *_:None);assert d.handoff_witness_policy=="overlapping_original_true_edges_v1"
  assert not d._ingress_batch_active and not any(c.grabbed for c in r.supervisor.channels.values())


@pytest.mark.parametrize("corrupt",["malformed","unauthenticated","overfull","stop_overfull"])
def test_browser_rejected_handoff_always_expires_once_and_stop_precedes_bad_poses(monkeypatch,corrupt):
 from queue import Empty
 from types import SimpleNamespace
 from teleop_v2.actions import WireAction,encode_action,parse_action
 from teleop_v2.transport import ParsedIntent
 import browser_actions
 f,s,d,observe=original_seed();row=next(x for x in f["events"]if x["original"]["kind"]=="intent");x=row["original"];raw=bytes.fromhex(x["raw_hex"]);pack=dict(kind="intent",data=raw,parsed_intent=ParsedIntent(raw),participant_id=s.owner,received_ns=x["received_ns"]);events=[]
 if corrupt=="malformed":packets=[dict(kind="intent",data=b"{}",participant_id=s.owner,received_ns=x["received_ns"])]
 elif corrupt=="unauthenticated":packets=[{**pack,"participant_id":"intruder"}]
 else:packets=[pack,pack,pack]
 if corrupt=="stop_overfull":
  stamp=replace(s.stamp("left"),grab_generation=0);a=WireAction("stop","same-handoff-stop",s.robot_id,s.owner,"global",stamp,1,22407000000,s.source_clock_epoch);b=encode_action(a);events=[dict(kind="action",data=b,parsed_action=parse_action(b),participant_id=s.owner,received_ns=f["batch_started_ns"])]
 class Transport:
  def take_browser_clock_receipt(self):raise Empty
  def offer_dispatch_ack(self,ack):return True
 owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions);owner.closed=False;owner._body_owner=True;owner._clock_failed=False;owner.proof=ClockProof(**row["proof"]);owner.rows=[];owner.dispatcher=d;owner.runtime=SimpleNamespace(supervisor=s,configuration=SimpleNamespace(arm_control_policy="ik_position_v1"));owner.route=SimpleNamespace(transport=Transport(),take_control_events=lambda:events,sync_revision=lambda:None);owner.counts=dict(actions=0,acks=0,ack_offer_losses=0,intents=0,intents_admitted=0,unqualified_clock=0,invalid_history=0)
 clock=[f["batch_started_ns"]]
 def now():clock[0]+=1000;return clock[0]
 monkeypatch.setattr(browser_actions.time,"monotonic_ns",now);monkeypatch.setattr(browser_actions.time,"sleep",lambda _:pytest.fail("ingress waited"));ticks=[];tick=d.tick
 def ticking(at):ticks.append(at);tick(at)
 monkeypatch.setattr(d,"tick",ticking)
 if "overfull"in corrupt:
  with pytest.raises(ValueError,match="bounded_owned_pose_handoff2"):owner.pump(packets)
 else:owner.pump(packets)
 assert len(ticks)==1 and not d._ingress_batch_active and owner.counts["intents_admitted"]==0
 assert not any(c.grabbed for c in s.channels.values())
 if corrupt=="stop_overfull":assert s.stop_latched and owner.rows[0]["ack"]["accepted"]is True


@pytest.mark.parametrize("side",["left","right"])
def test_one_original_pose_preserves_only_its_own_expiring_edges(side):
 f,s,d,observe=original_seed();row=next(x for x in f["events"]if x["original"]["kind"]=="intent"and json.loads(bytes.fromhex(x["original"]["raw_hex"]))["channel"]==side);x=row["original"];w=decode_intent(bytes.fromhex(x["raw_hex"]));i=to_domain_intent(w,ClockProof(**row["proof"]),x["received_ns"],expected_robot_id=s.robot_id,authenticated_participant=s.owner)
 with d.ingress_batch(lambda:x["received_ns"]+1):assert d.submit_bound_intent(i,w.state_binding,x["received_ns"])
 assert s.channels[side].grabbed and s.channels[side].generation==3 and s.focused
 other="right"if side=="left"else"left";assert not s.channels[other].grabbed
 assert set(d._intent_state_witnesses)=={"left","right"}and d._intent_state_witnesses[other][0].sequence==923
