"""Pure prospective torso/source checks; no owner/model/physics."""
from pathlib import Path
from collections import deque
from types import SimpleNamespace as NS
import copy,json,math
import numpy as np
import pytest
import g4_torso as torso
import read_g4_campaign as r
try:
    FIXTURE=json.loads(Path(__file__).with_name('g4_torso_fixture.json').read_text())
except FileNotFoundError:
    FIXTURE=None

@pytest.fixture
def historical_torso_fixture():
    if FIXTURE is None:
        pytest.skip('private historical torso fixture not supplied')
    return FIXTURE

def motif():
    # Same full-sized source shape, known vector velocity in the active cells.
    return [dict(time_s=i/60,goals={s:dict(position=[0.,0.,i/60*.2],orientation=[0.,0.,0.,1.])for s in ('left','right')})for i in range(10801)]

def browser():
    p=NS(course=dict(periodic_source=dict(arm_frame_policy=torso.POLICY,arm_phase_policy='original_clutch_pause_resume_at_squeeze_v1'),motif=dict(samples=motif())))
    b=r.BrowserState(p,None);b.start_ns=10_000_000_000
    return b

@pytest.mark.parametrize('item',FIXTURE['rows'] if FIXTURE is not None else [pytest.param(None, marks=pytest.mark.skip(reason='private historical torso fixture not supplied'))])
def test_saved_original_rotated_camera_base_head_lift(item):
    assert abs(torso.measured_torso(item['capture'])-item['original_torso'])<1e-12

@pytest.mark.parametrize('damage',['mount','nonfinite','nonrigid','stereo','source'])
def test_malformed_capture_is_rejected(damage,historical_torso_fixture):
    c=copy.deepcopy(historical_torso_fixture['rows'][0]['capture'])
    if damage=='mount':c['mount_hash']='wrong'
    elif damage=='nonfinite':c['base_world'][0]=math.nan
    elif damage=='nonrigid':c['left_world'][0]*=2
    elif damage=='stereo':c['right_world'][0]+=.01
    else:c['source']['clock_epoch']='wrong'
    with pytest.raises(ValueError):torso.measured_torso(c)

@pytest.mark.parametrize('damage',[None,'missing','wrong_time','stale','future','height','baseline','goal','orientation','unknown_reference'])
def test_actual_reader_original_capture_witness(damage,historical_torso_fixture):
    b=browser();c=copy.deepcopy(historical_torso_fixture['rows'][0]['capture']);stamp=int(c['source']['original_ns']);height=torso.measured_torso(c);source=12_000_000_000
    key=r.frame_key(c['reference']);b.capture_ring[key]=dict(capture=c,received_ns=source-1)
    b.latest_proof=(NS(bounds=lambda *a:(source-100_000_000,source-99_000_000)),source)
    goals={s:dict(position=torso.goal_position(b.parent.course['motif']['samples'],s,1.).tolist(),orientation=[0,0,0,1])for s in ('left','right')}
    sample=dict(arm_phase_ns=1_000_000_000,torso=dict(reference=c['reference'],source_ns=stamp,height_m=height,baseline_m=height),arm_goals=goals)
    if damage=='missing':sample.pop('torso')
    elif damage=='wrong_time':sample['torso']['source_ns']+=1
    elif damage=='stale':b.latest_proof=(NS(bounds=lambda *a:(source-500_000_000,source-1)),source)
    elif damage=='future':b.latest_proof=(NS(bounds=lambda *a:(source,source+1)),source)
    elif damage=='height':sample['torso']['height_m']+=.001
    elif damage=='baseline':sample['torso']['baseline_m']+=.001
    elif damage=='goal':sample['arm_goals']['left']['position'][2]+=.01
    elif damage=='orientation':sample['arm_goals']['left']['orientation']=[.1,0,0,math.sqrt(.99)]
    elif damage=='unknown_reference':sample['torso']['reference']=dict(c['reference'],frame_id=999999)
    if damage:
        with pytest.raises(ValueError):b.observe_torso(sample,source)
    else:
        b.observe_torso(sample,source);b.observe_torso(sample,source+1)
        assert len(b.torso_history)==2 and b.torso_origin==height
        b.torso_previous=(stamp+1,key)
        with pytest.raises(ValueError,match='order'):b.observe_torso(sample,source+2)

@pytest.mark.parametrize('lift_rate,expected',[(0.,.2),(.1,.3),(-.05,.15)])
def test_actual_reader_complete_vector_demand_and_zero_lift(lift_rate,expected):
    b=browser();start=b.start_ns
    b.arm_phase_history=deque([(start+i*1_000_000_000,i*1_000_000_000)for i in range(3)])
    b.torso_history=deque([(start+i*1_000_000_000,i*lift_rate)for i in range(3)])
    b.append_vector_demand(start,0.,start+1_000_000_000,1.,0.,lift_rate)
    b.append_vector_demand(start+1_000_000_000,1.,start+2_000_000_000,2.,lift_rate,2*lift_rate)
    curve={s:(np.arange(10801)/60,np.full(10800,.2),np.ones(10800,dtype=bool))for s in ('left','right')}
    demand,segments=b.motion_demand(curve,'left',.5,1.5)
    assert abs(demand-expected)<1e-12 and all(abs(x[2]-expected)<1e-12 for x in segments)
    assert sum(y-x for x,y,_,_ in segments)==pytest.approx(1.)


def test_saved_adverse_cases_translate_only_base_up_and_keep_rigid_orientation(historical_torso_fixture):
    for case in historical_torso_fixture['cases']:
        good=case['variants']['translate_goal_with_torso'];restored=case['variants']['restore_initial_torso']
        assert good['converged'] and restored['converged']
        assert good['goal'][:2]==restored['goal'][:2]
        assert .063<good['goal'][2]-restored['goal'][2]<.066

def test_vector_threshold_uses_combined_direction_and_original_350ms_onset():
    b=browser();start=b.start_ns
    for row in b.parent.course['motif']['samples']:
        for side in ('left','right'):row['goals'][side]['position'][2]=row['time_s']*.08
    b.append_vector_demand(start,0.,start+1_000_000_000,1.,0.,.05)
    demand,segments=b.motion_demand({},'left',.4,.6)
    assert demand==pytest.approx(.13) and all(x[3]for x in segments)
    _,early=b.motion_demand({},'left',.1,.2);assert not any(x[3]for x in early)
    for row in b.parent.course['motif']['samples']:
        if row['time_s']>1:
            for side in ('left','right'):row['goals'][side]['position'][2]=.08-(row['time_s']-1)*.2
    b.append_vector_demand(start+1_000_000_000,1.,start+2_000_000_000,2.,.05,.05)
    _,reversal=b.motion_demand({},'left',1.1,1.2);assert not any(x[3]for x in reversal)
    _,ready=b.motion_demand({},'left',1.4,1.5);assert all(x[3]for x in ready)
    assert len(b.vector_segments['left'])<=2048


def test_zero_lift_continuous_reversal_and_capture_steps_do_not_reset_allowance():
    b=browser();start=b.start_ns
    for i in range(60):
        t=i/60;lift=(i%2)*1e-7
        b.append_vector_demand(start+round(t*1e9),t,start+round((t+1/60)*1e9),t+1/60,lift,((i+1)%2)*1e-7)
    _,steady=b.motion_demand({},'left',.4,.9);assert all(x[3]for x in steady)
    for row in b.parent.course['motif']['samples']:
        if row['time_s']>1:
            for side in ('left','right'):row['goals'][side]['position'][2]=.2-(row['time_s']-1)*.2
    b.append_vector_demand(start+1_000_000_000,1.,start+2_000_000_000,2.,0.,0.)
    _,early=b.motion_demand({},'left',1.1,1.2);assert not any(x[3]for x in early)
    _,late=b.motion_demand({},'left',1.4,1.5);assert all(x[3]for x in late)
