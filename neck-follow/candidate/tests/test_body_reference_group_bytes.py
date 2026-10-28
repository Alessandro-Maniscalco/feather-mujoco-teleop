"""Public admission parity with the exact preserved old source,without a plant."""
from pathlib import Path
from dataclasses import replace
import hashlib,sys,types
import numpy as np
import pytest
from teleop_v2.body_references import BodyReferences
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_groups import GroupPlan,GROUPS,INDICES
from teleop_v2.motion import JointState,PolynomialTrajectory,PolynomialPhase
from teleop_v2.planner import PathCertificate

raw=(Path(__file__).parent/'fixtures/body_references_before_owner_budget_v1.txt').read_bytes()
assert hashlib.sha256(raw).hexdigest()=="ac79c399d4f078c670020662ae895675507bba69f0169bf84f0e505152b0d1c2"
old=types.ModuleType('teleop_v2._body_references_before_owner_budget');old.__package__='teleop_v2'
sys.modules[old.__name__]=old;exec(compile(raw,'preserved_old_body_references','exec'),old.__dict__)
PROFILE=BodyMotionProfile.load(Path(__file__).parents[1]/'profiles/body-motion-owner40-v070-prospective.json')

def case(cls,group,mutation=None):
    now=1_000_000_000;refs=cls(JointState.create(np.zeros(20)),PROFILE,'synthetic-model');snapshot=refs.snapshot(now,0.)
    whole=PolynomialTrajectory(.04,tuple((PolynomialPhase(.02,0.,0.,0.,0.),PolynomialPhase(.02,0.,0.,0.,0.))for _ in range(20)))
    ordinary=PolynomialTrajectory(.02,tuple((axis[0],)for axis in whole.axes[INDICES[group]]))
    certificate=PathCertificate(True,'synthetic parser fixture',1,1,0.,.04,refs.certificate_identity,np.zeros(30),0,proof_kind='scheduled')
    plan=GroupPlan(group,ordinary,whole,certificate,PROFILE.identity,1.,snapshot.key)
    deadline=now+100_000_000
    if mutation in ('position','velocity','acceleration','jerk','boundary','signed_zero'):
        fields={'position':dict(position=1e-12),'velocity':dict(velocity=1e-12),'acceleration':dict(acceleration=1e-12),'jerk':dict(jerk=1e-12),'boundary':dict(duration=float(np.nextafter(.02,1.))),'signed_zero':dict(position=-0.)}[mutation]
        phase=replace(ordinary.axes[0][0],**fields);axes=((phase,),)+ordinary.axes[1:]
        plan=replace(plan,ordinary=PolynomialTrajectory(phase.duration,axes))
    elif mutation=='nonfinite':object.__setattr__(ordinary.axes[0][0],'position',float('nan'))
    elif mutation=='method':object.__setattr__(ordinary,'sample',lambda *_:(_ for _ in()).throw(AssertionError('injected')))
    elif mutation=='whole_method':object.__setattr__(whole,'sample',lambda *_:(_ for _ in()).throw(AssertionError('injected')))
    elif mutation=='negative_duration':object.__setattr__(whole.axes[0][0],'duration',-.02)
    elif mutation=='whole_nonfinite':object.__setattr__(whole.axes[0][0],'jerk',float('inf'))
    elif mutation=='dimension':plan=replace(plan,ordinary=PolynomialTrajectory(.02,((PolynomialPhase(.02,0.,0.,0.,0.),),)*20))
    elif mutation=='declaration':plan=replace(plan,body_profile_identity='other')
    elif mutation=='origin':refs._refs[group].state.position[0]+=.001
    elif mutation=='activation':refs._step_index+=1
    elif mutation=='deadline':deadline=now
    elif mutation=='certificate':plan=replace(plan,certificate=replace(certificate,accepted=False))
    elif mutation=='certificate_model':plan=replace(plan,certificate=replace(certificate,model_identity='other'))
    elif mutation=='certificate_margin':plan=replace(plan,certificate=replace(certificate,minimum_margin_m=float('nan')))
    elif mutation=='certificate_horizon':plan=replace(plan,certificate=replace(certificate,horizon_s=.041))
    elif mutation=='context':plan=replace(plan,context_key='other')
    elif mutation=='full_prefix':plan=replace(plan,ordinary=PolynomialTrajectory(.04,whole.axes[INDICES[group]]))
    elif mutation=='tiny_prefix':
        phase=PolynomialPhase(float(np.nextafter(0.,1.)),0.,0.,0.,0.)
        first=PolynomialTrajectory(phase.duration,tuple((phase,)for _ in whole.axes[INDICES[group]]))
        plan=replace(plan,ordinary=first)
    try:
        prepared=refs.prepare_many((plan,),snapshot,now,{group:deadline})
        if prepared is None:return ('rejected',refs.last_rejection)
        members=prepared.members;refs.adopt(prepared)
        return ('accepted',members,refs.state.position.tobytes(),refs.state.velocity.tobytes(),refs.state.acceleration.tobytes(),refs.deadline(group))
    except (ValueError,TypeError,KeyError,AttributeError)as error:return ('exception',type(error).__name__,str(error))

@pytest.mark.parametrize('group',GROUPS)
@pytest.mark.parametrize('mutation',[None,'full_prefix','tiny_prefix','position','velocity','acceleration','jerk','boundary','signed_zero','nonfinite','method','whole_method','negative_duration','whole_nonfinite','dimension','declaration','origin','activation','deadline','certificate','certificate_model','certificate_margin','certificate_horizon','context'])
def test_exact_outcome_bytes_state_and_deadline_parity(group,mutation):
    before=case(old.BodyReferences,group,mutation);after=case(BodyReferences,group,mutation)
    assert before==after
    if mutation in (None,'full_prefix'):assert after[0]=='accepted'
    else:assert after[0]!='accepted'
