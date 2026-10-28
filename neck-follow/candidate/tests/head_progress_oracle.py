"""Exact finite reference progression, not an owner/plant or actuation test."""
from pathlib import Path
import json,time
import numpy as np
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_groups import BodyReferenceContext,GroupProfile,reference_context,INDICES
from teleop_v2.motion import ReferenceExecutor,JointState
from teleop_v2.body_polynomial_codec import encode

def progression(body,geometry,source_contexts,qpos,targets,*,initial_yaw=None,period_cycles=1,expire_after=None):
 contexts={n:BodyReferenceContext('hold',JointState.create(x.state.position),0.,0,None,None)for n,x in source_contexts.items()};q=qpos.copy()
 initial=contexts['head'].state.position.copy()
 if initial_yaw is not None:initial[0]=initial_yaw
 r=ReferenceExecutor(initial,GroupProfile(body,'head'));pathbytes=None;planner=BodyBatchPlanner(geometry,body,search_policy='arm_two_cycle_head_half_body_full_v1');now=1_000_000_000;rows=[]
 for cycle,target in enumerate(targets):
  contexts['head']=reference_context(r,pathbytes)
  for n,x in contexts.items():q[geometry.qids[INDICES[n]]]=x.state.position
  began=time.monotonic_ns();plans=None
  if cycle%period_cycles==0 and(expire_after is None or cycle<expire_after):plans=planner.propose(contexts,{'head':GroupTarget('position',tuple(target),.16)},q,submitted_ns=now,delay_s=.04,deadline_ns=began+40_000_000)
  for step in range(20):r.advance(.002,now+(step+1)*2_000_000)
  now+=40_000_000
  if plans:
   p=plans[0];r.commit(p.scheduled,now+160_000_000,pursuit_budget_ns=round(p.ordinary.duration*1e9));pathbytes=encode(p.scheduled)
  rows.append(dict(cycle=cycle,time_s=(cycle+1)*.04,target=list(target),position=r.state.position.tolist(),velocity=r.state.velocity.tolist(),acceleration=r.state.acceleration.tolist(),mode=r.mode,accepted=plans is not None,wall_ns=time.monotonic_ns()-began,attempts=planner.last_attempts if cycle%period_cycles==0 else []))
 return rows
