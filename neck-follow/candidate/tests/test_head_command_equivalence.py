"""Physical mapped head equality retains original authority and diagnostic identity."""
from pathlib import Path
from types import SimpleNamespace
from dataclasses import replace
import hashlib,json,math
import pytest
from teleop_v2.body_runtime import BodyRuntime,PendingBodyJob,HEAD_COMMAND_ROUNDOFF_RAD
from teleop_v2.body_inputs import BodyControls,BodyVelocity
from teleop_v2.domain import MS
from test_domain import Rig
FIX=Path(__file__).parent/'fixtures/head-service-equivalence-v1.json'
def setup(group='head'):
 rig=Rig();s=rig.s;now=rig.now;r=BodyRuntime.__new__(BodyRuntime);r.supervisor=s;r._context=lambda:('current',);r.profile=SimpleNamespace(raw={'unchanged_body_command_policy':'original_200ms_v1','neck_following':{'max_submitted_source_lag_ns':60*MS}})
 old=rig.time(now-80*MS,epoch='xr');latest=rig.time(now,epoch='xr');orientation=(0.,0.,0.,1.);target=(.6786784072777885,1.3613568165555772)
 r.head=SimpleNamespace(available=lambda *_:True,latest=SimpleNamespace(source=latest,orientation=orientation,target=target));r.body_inputs=SimpleNamespace(controls=BodyControls((0.,-1.),(0.,-1.),True,True));r._body_intent=lambda _:BodyVelocity(.25,0.,.02,True,True,latest,2)
 p=PendingBodyJob('body:original','body',None,None,now-30*MS,now+MS,now+30*MS,('current',),{group:old.earliest_ns+200*MS},{group:old},{group:rig.frame},command_values=((group,r._command_value(group)),))
 return r,now,p
@pytest.mark.parametrize('identity,accepted',[('body:110',True),('body:111',False)])
def test_original110_roundoff_equivalent_but111_reversal_is_changed(identity,accepted):
 row=next(x for x in json.loads(FIX.read_text())['rows']if x['identity']==identity);r,now,p=setup();original=row['orientation_vs_submitted'][0][1];p.command_values=(('head',(tuple(original[0]),tuple(original[1]))),);r.head.latest.orientation=tuple(row['latest_orientation']);r.head.latest.target=tuple(row['mapped_latest_target']);old=p.sources['head'];deadline=p.deadlines['head']
 assert row['worker_error']is None and row['result_accepted']and row['worker_finished_ns']<row['worker_deadline_ns']
 assert p.command_values[0][1]!=r._command_value('head')
 assert r._source_admission(p,now)is accepted
 assert p.sources['head']is old and p.deadlines['head']==deadline and p.command_values[0][1][0]==tuple(original[0])
 assert p.unchanged_source_lags==(('head',80*MS),)if accepted else p.unchanged_source_lags==()
@pytest.mark.parametrize('delta,accepted',[(0.,True),(HEAD_COMMAND_ROUNDOFF_RAD,True),(math.nextafter(HEAD_COMMAND_ROUNDOFF_RAD,math.inf),False),(.000000000001,False),(.01,False)])
def test_exact_finite_roundoff_boundary_is_not_tracking_tolerance(delta,accepted):
 assert HEAD_COMMAND_ROUNDOFF_RAD==8*math.ulp(1.)and HEAD_COMMAND_ROUNDOFF_RAD<2e-15
 a=((0.,0.,0.,1.),(0.,1.));b=((.1,0.,0.,.99),(delta,1.));assert BodyRuntime._same_command_value('head',a,b)is accepted
@pytest.mark.parametrize('fault',['deadline','cutoff','proof','clock','context','stop','identity','video','missing_original','changed_target','input_expiry'])
def test_equivalent_head_never_bypasses_any_other_source_or_authority_gate(fault):
 r,now,p=setup();r.head.latest.orientation=(.1,0.,0.,.99)
 if fault=='deadline':p.deadlines['head']=now
 elif fault=='cutoff':p.cutoff_ns=now
 elif fault=='proof':p.sources['head']=replace(p.sources['head'],proof_expires_ns=now-1)
 elif fault=='clock':r.supervisor.clock_valid=False
 elif fault=='context':p.context=('retired',)
 elif fault=='stop':r.supervisor.stop_latched=True
 elif fault=='identity':r.head.available=lambda *_:False
 elif fault=='video':r.supervisor._execution_video_reason=lambda *_:'stale'
 elif fault=='missing_original':p.command_values=()
 elif fault=='changed_target':r.head.latest.target=(.67,1.3613568165555772)
 else:p.sources['head']=replace(p.sources['head'],earliest_ns=now-201*MS,latest_ns=now-200*MS)
 assert not r._source_admission(p,now)
@pytest.mark.parametrize('group',['steering','torso'])
@pytest.mark.parametrize('changed',[False,True])
def test_base_and_torso_commands_retain_exact_equality(group,changed):
 r,now,p=setup(group)
 if changed:r.body_inputs.controls=BodyControls((0.,-1.+HEAD_COMMAND_ROUNDOFF_RAD),(0.,-1.),True,True)
 assert r._source_admission(p,now)is(not changed)
@pytest.mark.parametrize('bad',[None,(),((0.,0.,0.,1.),(float('nan'),1.)),((0.,0.,0.,1.),(0.,float('inf'))),((0.,0.,0.,1.),(False,1.)),((0.,0.,1.),(0.,1.))])
def test_missing_malformed_or_nonfinite_command_cannot_use_equivalence(bad):assert not BodyRuntime._same_command_value('head',bad,((0.,0.,0.,1.),(0.,1.)))
