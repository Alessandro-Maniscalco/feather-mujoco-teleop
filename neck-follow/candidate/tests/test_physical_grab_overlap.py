"""Exact V6 wire/proof production grab handoff; no owner/plant construction."""
from pathlib import Path
from dataclasses import replace,asdict
import json
import pytest
from teleop_v2.actions import ActionDispatcher,decode_action,encode_action,SelectionEvidence
from teleop_v2.domain import Supervisor,SourceTime,Observation,FrameReference,PresentedFrame
from teleop_v2.mapping import Pose
from teleop_v2.transport import ClockProof
R=json.loads((Path(__file__).parent/"fixtures/v6-physical-grab-handoff.json").read_text())["rows"];P=[r for r in R if r["kind"]=="clock_proof"]
A=[(r,decode_action(bytes.fromhex(r["raw_hex"])))for r in R if r["kind"]=="action"]
G=[(r,w)for r,w in A if w.action_type=="begin_grab"]
H=[(r,w)for r,w in A if w.sequence==64 and w.action_type in("tracking","grip","focus","neutral")]
N=[(r,w)for r,w in A if w.sequence==65 and w.action_type in("tracking","grip","focus","neutral")]
def proof(now):return ClockProof(**max((r for r in P if r["received_ns"]<=now),key=lambda r:r["received_ns"])["proof"])
def rig(selected=True):
 w=G[0][1];now=min(r["received_ns"]for r,w in H)-1000;captures={}
 s=Supervisor(robot_id=w.robot_id,config_hash=w.stamp.config_hash,model_hash=w.stamp.model_hash,source_clock_epoch=w.clock_epoch,plant_clock_epoch="virtual",resolve_capture=captures.get,require_enable=True,initial_alignment_policy="enable_reserved_revision_exact500ms_v1")
 assert s.connect(w.participant_id,w.stamp.session_epoch,now,authenticated=True)
 source=SourceTime("virtual",now,now,now+1_000_000_000)
 for side in s.channels:
  s.set_tracking(side,True,now);s.grip(side,False,w.participant_id,s.session_epoch,now)
  assert s.observe(Observation(side,1,(source,)*3,(0.,0.),(0.,0.),(0.,0.)),now)
  assert s.mark_rest(side,1,now,braking_reference_complete=True)
 ref=w.presented_frame.reference;captures[ref]=SourceTime("virtual",now-200_000_000,now-200_000_000,now+1_000_000_000)
 assert s.present(PresentedFrame(ref,now,now+1_000_000_000),w.participant_id,s.session_epoch,now)
 s.set_health(now,sticks_neutral=True)
 assert s.enable_operation(w.participant_id,s.session_epoch,now,support_enabled=True)
 assert s.calibrate(w.participant_id,s.session_epoch,now)
 for side in s.channels:assert s.grip(side,False,w.participant_id,s.session_epoch,now)
 assert s.stamp("left")==w.stamp
 anchors={wire.channel:Pose(tuple(row["ack"]["anchor"]["position"]),tuple(row["ack"]["anchor"]["orientation"]))for row,wire in G}
 d=ActionDispatcher(s,select=lambda side,witness,frame,obs,now:SelectionEvidence(anchors[side],obs.sequence,frame.reference),physical_continuity_policy="same_grab_edge_v2",state_witness_policy="pose_true_edge_generations_v2",ingress_policy="complete_owned_ingress_before_expiry_v1",handoff_witness_policy="overlapping_original_true_edges_v1" if selected else None)
 def send(row,wire=None,now=None):return d.dispatch(encode_action(wire)if wire else bytes.fromhex(row["raw_hex"]),row["received_ns"]if now is None else now,authenticated_participant=w.participant_id,proof=proof(row["received_ns"]if now is None else now))
 with d.ingress_batch(lambda:G[-1][0]["received_ns"]+1):
  for row,wire in H+G:
   ack=send(row,wire);assert ack.accepted,(wire.action_type,wire.channel,ack.reason)
 assert all(c.grabbed and c.tracked and c.grip_pressed and c.generation==3 for c in s.channels.values())

 return s,d,send

@pytest.mark.parametrize("selected",[False,True])
def test_exact_v6_first_postgrab_group65(selected):
 s,d,send=rig(selected);acks=[]
 with d.ingress_batch(lambda:N[-1][0]["received_ns"]+1):
  for r,w in N:acks.append((w,send(r,w)))
 for w,ack in acks:
  if w.action_type in("tracking","grip"):
   assert ack.accepted is selected
   assert ack.reason==("physical_continuity"if selected else"action_generation")
 assert all(c.grabbed is selected and c.generation==(3 if selected else 4)and c.latest is None for c in s.channels.values())
 assert not d._intent_state_witnesses

@pytest.mark.parametrize("selected",[False,True])
def test_existing_prior_fresh_continuity_does_not_require_overlap_policy(selected):
 s,d,send=rig(selected);r,w=N[0]
 with d.ingress_batch(lambda:r["native_received_ns"]):ack=send(r,w,r["native_received_ns"])
 assert ack.accepted and ack.reason=="physical_continuity"

@pytest.mark.parametrize("negative",["prior_expiry_tick","tracking_loss_restored","focus_loss_restored","grip_release_restored","health_loss_restored","clock_loss_restored","Stop","edge","edge_time","session","config","model","scene","calibration","new_grab","outside_batch","source_expired","source_future","wrong_clock","unhealthy","unfocused","clock_invalid","not_grabbed","not_tracked","grip_released"])
def test_overlap_cannot_revive_prior_fences_or_override_current_inputs(negative):
 s,d,send=rig();r,w=N[0];now=r["received_ns"]
 if negative=="prior_expiry_tick":d.tick(d._leases["tracking:left"].source.earliest_ns+200_000_000)
 elif negative=="tracking_loss_restored":s.set_tracking("left",False,now-1);s.set_tracking("left",True,now-1)
 elif negative=="focus_loss_restored":s.set_health(now-1,focused=False);s.set_health(now-1,focused=True)
 elif negative=="health_loss_restored":s.set_health(now-1,healthy=False);s.set_health(now-1,healthy=True)
 elif negative=="clock_loss_restored":s.set_health(now-1,clock_valid=False);s.set_health(now-1,clock_valid=True)
 elif negative=="grip_release_restored":s.grip("left",False,w.participant_id,s.session_epoch,now-1);s.grip("left",True,w.participant_id,s.session_epoch,now-1)
 elif negative=="Stop":s.stop("stop",w.participant_id,s.session_epoch,now-1)
 elif negative=="edge":w=replace(w,edge_generation=w.edge_generation+2,edge_source_ns=w.source_time_ns)
 elif negative=="edge_time":w=replace(w,edge_source_ns=w.edge_source_ns+1)
 elif negative in("session","config","model","scene","calibration","new_grab"):
  name={"session":"session_epoch","config":"config_hash","model":"model_hash","scene":"scene_revision","calibration":"calibration_revision","new_grab":"grab_generation"}[negative];v=getattr(w.stamp,name);w=replace(w,stamp=replace(w.stamp,**{name:v+"-bad"if isinstance(v,str)else v+2}))
 elif negative=="source_expired":w=replace(w,source_time_ns=w.source_time_ns-200_000_000)
 elif negative=="source_future":w=replace(w,source_time_ns=w.source_time_ns+200_000_000)
 elif negative=="wrong_clock":w=replace(w,clock_epoch=w.clock_epoch+"-bad")
 elif negative=="unhealthy":s.healthy=False
 elif negative=="unfocused":s.focused=False
 elif negative=="clock_invalid":s.clock_valid=False
 elif negative=="not_grabbed":s.channels["left"].grabbed=False
 elif negative=="not_tracked":s.channels["left"].tracked=False
 elif negative=="grip_released":s.channels["left"].grip_pressed=False
 if negative=="outside_batch":ack=send(r,w)
 else:
  with d.ingress_batch(lambda:now):ack=send(r,w)
 assert ack is None or not ack.accepted,(negative,ack)
 assert all(c.latest is None for c in s.channels.values())

@pytest.mark.parametrize("overlap_ns,expected",[(1,True),(0,False),(-1,False)])
def test_existing_original_overlap_is_strict_at_exact_boundary(overlap_ns,expected):
 s,d,send=rig();r,w=N[0];old=d._leases["tracking:left"].source;now=r["received_ns"]
 source=proof(now).map(w.source_time_ns,now)
 source=replace(source,earliest_ns=now-50_000_000,latest_ns=old.earliest_ns+200_000_000-overlap_ns)
 with d.ingress_batch(lambda:now):assert d._physical_continuity(w,s.stamp("left"),source,now)is expected


def test_new_physical_source_expires_at_its_own_original200ms():
 s,d,send=rig();r,w=N[0]
 with d.ingress_batch(lambda:r["received_ns"]):assert send(r,w).accepted
 lease=d._leases["tracking:left"];deadline=lease.source.earliest_ns+200_000_000
 # Isolate this stream; independent old grip/right leases cannot obscure its boundary.
 d._leases={"tracking:left":lease}
 d.tick(deadline-1);assert s.channels["left"].tracked
 d.tick(deadline);assert not s.channels["left"].tracked and not s.channels["left"].grabbed
 assert d._leases["tracking:left"].source is lease.source


def test_same_packet_replay_cannot_renew_physical_source():
 s,d,send=rig();r,w=N[0]
 with d.ingress_batch(lambda:r["received_ns"]):first=send(r,w);source=d._leases["tracking:left"].source;second=send(r,w)
 assert first==second and second.accepted and d._leases["tracking:left"].source is source


def test_enable_health_handoff_is_not_used_for_this_grip_true_transition():
 s,d,send=rig();assert d._enable_health_handoff is None
 assert all(c.grabbed and c.grip_pressed for c in s.channels.values())
 assert d._physical_grab_fences["left"]==(G[0][1].stamp,s.stamp("left"))

@pytest.mark.parametrize("gate",["batch","physical_policy","overlap_policy","original_order","prior_proof_expired","different_physical_edge","different_grab_fence","prior_false_state","foreign_lease_stamp"])
def test_shared_overlap_path_requires_every_existing_handoff_gate(gate):
 s,d,send=rig();r,w=N[0];now=r["received_ns"];source=proof(now).map(w.source_time_ns,now);lease=d._leases["tracking:left"]
 if gate=="physical_policy":d.physical_continuity_policy="strict_generation_v1"
 if gate=="overlap_policy":d.handoff_witness_policy=None
 if gate=="original_order":source=replace(source,original_ns=lease.source.original)
 if gate=="prior_proof_expired":d._leases["tracking:left"]=replace(lease,source=replace(lease.source,proof_expires_ns=source.latest_ns))
 if gate=="different_physical_edge":w=replace(w,edge_generation=w.edge_generation+1)
 if gate=="prior_false_state":d._leases["tracking:left"]=replace(lease,pressed=False)
 if gate=="foreign_lease_stamp":d._leases["tracking:left"]=replace(lease,stamp=replace(lease.stamp,grab_generation=99))
 if gate=="different_grab_fence":d._physical_grab_fences["left"]=(w.stamp,replace(s.stamp("left"),grab_generation=99))
 if gate=="batch":assert not d._physical_continuity(w,s.stamp("left"),source,now)
 else:
  with d.ingress_batch(lambda:now):assert not d._physical_continuity(w,s.stamp("left"),source,now)
 assert not any(c.latest is not None for c in s.channels.values())
