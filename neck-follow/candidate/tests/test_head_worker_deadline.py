"""Bounded complete head search on original jobs47/51; no authority extension."""
from pathlib import Path
from dataclasses import replace
import hashlib,json,pickle,time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_planning import planning_factory
from teleop_v2.body_groups import BodyReferenceContext,GroupProfile,GROUPS,INDICES
from teleop_v2.body_polynomial_codec import encode
from teleop_v2.motion import JointState
ROOT=Path(__file__).resolve().parents[1]
FIX=ROOT/'tests/fixtures/head-worker-deadline-v1'
NEW='arm_two_cycle_head_full_body_full_v1'
OLD='arm_two_cycle_head_half_body_full_v1'
@pytest.fixture(scope='module')
def original():
 index=json.loads((FIX/'index.json').read_text())
 for n,h in index['files'].items():assert hashlib.sha256((FIX/n).read_bytes()).hexdigest()==h
 raw=json.loads((FIX/'configuration.json').read_text());raw['files']=tuple((str(ROOT/'profiles'/Path(p).name),h)for p,h in raw['files'])
 for k in ('initial_qpos','park_position','root_errors'):raw[k]=tuple(raw[k])
 raw['controls']=BodyInputPolicy(**raw['controls']);cfg=BodyConfiguration(**raw);plant=cfg.plant();geometry=cfg.geometry(plant.model)
 jobs={n:pickle.loads((FIX/(n.replace(':','-')+'.pickle')).read_bytes())for n in('body:47','body:51')}
 return cfg,geometry,jobs,index
@pytest.mark.parametrize('identity',['body:47','body:51'])
def test_original_deadline_failure_is_preserved_and_existing_slow_variant_now_first(original,identity):
 cfg,g,jobs,index=original;j=jobs[identity];failure=next(x for x in index['original_failures']if x['identity']==identity)
 assert failure['error']=='expired_during_work'and failure['over_deadline_ns']>0
 compute=planning_factory(cfg,'body');deadline=time.monotonic_ns()+40000000;answer=compute(dict(j.payload,deadline_ns=deadline));assert answer['accepted']and time.monotonic_ns()<deadline
 assert answer['attempts'][0]['head_velocity_scale']==.75 and len(answer['attempts'])==1
 plan=answer['plans'][0];assert plan.group=='head'and plan.certificate.accepted and len(plan.complete_body.axes)==20
 assert plan.ordinary.duration==j.payload['targets']['head'].ordinary_s
 assert plan.scheduled.sample(0.).position.shape==(2,)
@pytest.mark.parametrize('policy',[OLD,NEW])
@pytest.mark.parametrize('target_kind',['interior','saturated'])
def test_search_order_changes_only_selected_saturated_target_and_full_proof_still_decisive(original,policy,target_kind):
 cfg,g,jobs,_=original;body=cfg.load()[1];j=jobs['body:47'];contexts={n:BodyReferenceContext('hold',JointState.create(c.state.position),0.,0,None,None)for n,c in j.payload['references'].items()};q=j.payload['qpos'].copy();head=contexts['head'].state.position.copy();head[0]=0.;contexts['head']=BodyReferenceContext('hold',JointState.create(head),0.,0,None,None)
 for n,c in contexts.items():q[g.qids[INDICES[n]]]=c.state.position
 goal=(.6786784072777885,1.361356816555577)if target_kind=='saturated'else(.1,1.)
 p=BodyBatchPlanner(g,body,search_policy=policy);answer=p.propose(contexts,{'head':GroupTarget('position',goal,.1)},q,submitted_ns=1000000000,delay_s=.04,deadline_ns=time.monotonic_ns()+40000000)
 assert answer is not None and answer[0].certificate.accepted
 assert p.last_attempts[0]['head_velocity_scale']==(.75 if policy==NEW and target_kind=='saturated'else 1.)
@pytest.mark.parametrize('members',[('left',),('right',),('left','right')])
def test_arm_only_curves_and_complete_graphs_stay_byte_exact_across_selected_search(original,members):
 cfg,g,jobs,_=original;body=cfg.load()[1];j=jobs['body:47'];contexts=j.payload['references'];targets={n:GroupTarget('position',tuple(float(x)for x in contexts[n].state.position),.16)for n in members};answers=[]
 for policy in (OLD,NEW):
  p=BodyBatchPlanner(g,body,search_policy=policy);answer=p.propose(contexts,targets,j.payload['qpos'],submitted_ns=j.payload['submitted_ns'],delay_s=j.payload['delay_s'],deadline_ns=time.monotonic_ns()+40000000);assert answer
  answers.append({x.group:x for x in answer})
 for n in members:
  assert answers[0][n].ordinary.duration==answers[1][n].ordinary.duration==.08
  assert encode(answers[0][n].ordinary)==encode(answers[1][n].ordinary)
  assert encode(answers[0][n].complete_body)==encode(answers[1][n].complete_body)
def test_expired_worker_has_no_result_or_attempt_even_for_preferred_saturated_head(original):
 cfg,g,jobs,_=original;compute=planning_factory(cfg,'body');assert compute(dict(jobs['body:47'].payload,deadline_ns=time.monotonic_ns()-1))==dict(accepted=False,reason='worker_deadline')
