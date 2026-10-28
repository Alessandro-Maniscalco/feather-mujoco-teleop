"""Original command equivalence never renews a source or hides a reversal."""
from types import SimpleNamespace
import pytest
from teleop_v2.body_runtime import BodyRuntime,PendingBodyJob
from teleop_v2.body_inputs import BodyControls,BodyVelocity
from teleop_v2.domain import MS
from test_domain import Rig


@pytest.mark.parametrize('group',['head','steering','torso'])
@pytest.mark.parametrize('lag_ms',[40,50,60,61])
@pytest.mark.parametrize('head_limit_ms',[40,60])
def test_head_only_bound_never_relaxes_changed_sticks_or_source_deadline(group,lag_ms,head_limit_ms):
    rig=Rig();s=rig.s;now=rig.now;r=BodyRuntime.__new__(BodyRuntime);r.supervisor=s
    r.profile=SimpleNamespace(raw={'neck_following':{'max_submitted_source_lag_ns':head_limit_ms*MS}})
    r._context=lambda:('current',);old=rig.time(now-lag_ms*MS,epoch='xr');latest=rig.time(now,epoch='xr')
    r.head=SimpleNamespace(available=lambda *_:True,latest=SimpleNamespace(source=latest))
    r._body_intent=lambda _:BodyVelocity(.25,0.,.02,True,True,latest,2)
    p=PendingBodyJob('body:head','body',None,None,now-30*MS,now+MS,now+30*MS,('current',),
        {group:old.earliest_ns+200*MS},{group:old},{group:rig.frame})
    accepted=lag_ms<=(head_limit_ms if group=='head'else 40)
    assert r._source_admission(p,now)is accepted
    assert p.head_source_lag_ns==(lag_ms*MS if accepted and group=='head'and lag_ms>40 else None)
    assert p.sources[group]is old and p.deadlines[group]==old.earliest_ns+200*MS


@pytest.mark.parametrize('lag,policy,accepted',[(40_000_000,None,True),(60_000_000,'head_only_60ms_v1',True),
    (60_000_000,None,False),(61_000_000,'head_only_60ms_v1',False),(40_000_000,'unknown',False)])
def test_neck_policy_requires_explicit_selected_bound(lag,policy,accepted):
    from pathlib import Path
    import copy,json
    from teleop_v2.model import PROJECT,SimulationProfile
    from teleop_v2.neck_geometry import NeckPolicy
    raw=json.loads((PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-v070-current-prospective.json').read_text())
    raw['neck_following']['max_submitted_source_lag_ns']=lag
    if policy is not None:raw['neck_following']['source_lag_policy']=policy
    if accepted:assert NeckPolicy.from_profile(SimulationProfile(raw)).raw['max_submitted_source_lag_ns']==lag
    else:
        with pytest.raises(ValueError,match='explicit_neck_profile_required'):NeckPolicy.from_profile(SimulationProfile(raw))


@pytest.mark.parametrize('selected',[False,True])
@pytest.mark.parametrize('fault',[None,'reverse','release','expired','context','video','clock','missing_original'])
def test_identical_command_exception_preserves_original_deadline_and_all_other_gates(selected,fault):
    rig=Rig();s=rig.s;now=rig.now
    controls=BodyControls((0.,-1.),(0.,0.),True,False)
    r=BodyRuntime.__new__(BodyRuntime);r.supervisor=s
    r.profile=SimpleNamespace(raw={'unchanged_body_command_policy':'original_200ms_v1'}if selected else{})
    r.body_inputs=SimpleNamespace(controls=controls);r._context=lambda:('current',)
    old=rig.time(now-80*MS,epoch='xr');latest=rig.time(now,epoch='xr')
    r._body_intent=lambda _:BodyVelocity(.25,0.,0.,fault!='release',False,latest,2)
    pending=PendingBodyJob('body:test','body',None,None,now-30*MS,now+MS,now+30*MS,
        ('current',),{'steering':old.earliest_ns+200*MS},{'steering':old},{'steering':rig.frame},
        command_values=(('steering',controls),))
    if fault=='reverse':r.body_inputs.controls=BodyControls((0.,1.),(0.,0.),True,False)
    if fault=='expired':pending.deadlines['steering']=now
    if fault=='context':pending.context=('retired',)
    if fault=='video':s.presentation=None;pending.frames['steering']=None
    if fault=='clock':s.clock_valid=False
    if fault=='missing_original':pending.command_values=()
    assert r._source_admission(pending,now)==(selected and fault is None)
    assert pending.sources['steering']is old and pending.deadlines['steering']==(now if fault=='expired'else old.earliest_ns+200*MS)
    if selected and fault is None:assert pending.unchanged_source_lags==(('steering',80*MS),)
