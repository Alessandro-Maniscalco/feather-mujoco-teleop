"""Golden controller points and adversarial oracle inputs; no physics claim."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import copy
from types import SimpleNamespace
import numpy as np
import pytest
from controller_course import controller_pose_at
from motion_course_oracles import motion_course_oracle, rotation
from teleop_v2.mapping import GrabMapping, Pose
from scripted_operator import ChannelTrajectory


@pytest.mark.parametrize('seconds,position,yaw',[(0,(0,0,0),0),(1,(0,0,.002),0),(2,(0,0,.004),0),
    (3,(.002,0,.006),.05),(4,(.004,0,.004),0),(5,(.002,0,.004),0),(6,(0,0,.004),0),(20,(0,0,.004),0)])
def test_golden_source_points_and_unscaled_rotations(seconds,position,yaw):
    p=controller_pose_at(seconds)
    np.testing.assert_allclose(p.position,position,atol=1e-16)
    np.testing.assert_allclose(p.orientation,(0,0,np.sin(yaw/2),np.cos(yaw/2)),atol=1e-16)


@pytest.mark.parametrize('seconds',[-1,float('nan'),float('inf'),True])
def test_bad_original_elapsed_time_refuses(seconds):
    with pytest.raises(ValueError):controller_pose_at(seconds)


def test_native_source_mapping_is_cumulative_gain_two_in_noncommuting_anchor_frame():
    anchor=Pose((.4,-.2,.8),(np.sin(.15),0,0,np.cos(.15)))
    mapping=GrabMapping(anchor,Pose((0,0,0),(0,0,0,1)),tuple(map(tuple,np.eye(3))))
    source=ChannelTrajectory('sim','operator',None,mapping,1_000_000_000,'motion-course',True)
    goal=source.goal_at(4_000_000_000)
    np.testing.assert_allclose(goal.position,(.404,-.2,.812),atol=1e-15)
    rz=np.array([[np.cos(.05),-np.sin(.05),0],[np.sin(.05),np.cos(.05),0],[0,0,1]])
    np.testing.assert_allclose(rotation(goal.orientation),rz@rotation(anchor.orientation),atol=1e-15)
    assert source.goal_at(7_000_000_000)==source.goal_at(20_000_000_000)


def ideal(period_ns=20_000_000):
    base=1_000_000_000;start=base+200_000_000;release=base+13_000_000_000
    anchors={'left':Pose((.4,-.2,.8),(0,0,0,1)),'right':Pose((.4,.2,.8),(0,0,0,1))}
    rows=[]
    for n in range(14_000_000_000//period_ns+1):
        now=base+n*period_ns;goals={};measured={}
        for side,anchor in anchors.items():
            mapping=GrabMapping(anchor,Pose((0,0,0),(0,0,0,1)),tuple(map(tuple,np.eye(3))))
            actual=mapping.goal(controller_pose_at(max(0,(now-start)/1e9)))
            measured[side]={'position':list(actual.position),'rotation':rotation(actual.orientation).tolist()}
            if now>=start:
                sample=max(start,now-5_000_000);goal=mapping.goal(controller_pose_at((sample-start)/1e9))
                goals[side]={'position':list(goal.position),'orientation':list(goal.orientation),'sample_ns':sample}
        rows.append({'time_ns':now,'simulation_time_s':n*period_ns/1e9,'requested_goals':goals,'measured_wrists_base':measured,
            'position':[0.]*14,'velocity':[0.]*14,'acceleration':[0.]*14,
            'reference':[0.]*14,'reference_velocity':[0.]*14,'reference_acceleration':[0.]*14,
            'modes':{side:'hold' if now>=release+40_000_000 else 'pursuit' for side in anchors}})
    actions=[{'action':'first-grab','channel':side,'accepted':True,'time_ns':start,
              'anchor':{'position':a.position,'orientation':a.orientation}} for side,a in anchors.items()]
    actions.append({'action':'course-release','time_ns':release})
    history=[]
    for side in anchors:
        history.extend([{'kind':'sent','action_type':'release','channel':side,'action_id':'release-'+side,'source_ns':release},
            {'kind':'ack','action_id':'release-'+side,'accepted':True,'ack_ns':release+20_000_000}])
    return rows,actions,history,start,release


def evaluate(rows,actions,history):
    return motion_course_oracle(rows,actions,{'stationary_velocity_rad_s':.001,'stationary_acceleration_rad_s2':.01,'tracking_error_rad':.01},
        history,period_ns=20_000_000,reference_limits={k:np.ones(14) for k in ('velocity','acceleration','jerk')})


def test_full_ideal_oracle_fixture_passes_only_its_explicit_pure_scope():
    rows,actions,history,_,_=ideal();checks,evidence=evaluate(rows,actions,history)
    assert all(checks.values()),[k for k,v in checks.items() if not v]
    assert evidence['arms']['left']['settled_span_s']>=.5


@pytest.mark.parametrize('failure,key',[
    ('mapping','left_course_gain_and_rotation_mapping'),
    ('cached','left_course_original_source_fresh_and_advancing'),
    ('stopped_curve','left_course_curve_measured_progress'),
    ('no_arrival','left_course_measured_arrival_and_half_second_settle'),
    ('short_settle','left_course_measured_arrival_and_half_second_settle'),
    ('gap','course_record_cadence'),
    ('pursuit_after_release','left_course_release_ack_and_no_old_pursuit'),
    ('reference_jump','course_reference_pva_continuity')])
def test_oracle_refuses_missing_motion_timing_arrival_or_authority(failure,key):
    rows,actions,history,start,release=ideal()
    if failure=='gap':del rows[350]
    elif failure=='reference_jump':rows[350]['reference'][0]=.01
    for row in rows:
        t=(row['time_ns']-start)/1e9;goal=row['requested_goals'].get('left')
        if failure=='mapping' and goal:goal['position'][0]+=.001
        if failure=='cached' and goal:goal['sample_ns']=start
        if failure=='stopped_curve' and 2.5<=t<=3.8:row['measured_wrists_base']['left']['position']=[.4,-.2,.808]
        if failure=='no_arrival' and t>=6:row['measured_wrists_base']['left']['position'][0]+=.006
        if failure=='short_settle' and t>=6 and not 6<=t<6.49:row['measured_wrists_base']['left']['position'][0]+=.006
        if failure=='pursuit_after_release' and row['time_ns']>=release:row['modes']['left']='pursuit'
    checks,_=evaluate(rows,actions,history)
    assert not checks[key]


OWNER_30_APPROVAL='3638389e39567a41ab8845adcef13e5ee505025e6a20942326458f22e08449c6'


def trace30(rows):
    times=[]
    for r in rows:
        r.setdefault('owner_cycle_started_ns',r['time_ns']-1_500_000)
        r.setdefault('joint_effort',[0.]*14);r.setdefault('actuator_force',[0.]*14)
        for step in range(15):
            times.append((r['time_ns']-(14-step)*100_000,round(r['simulation_time_s']*1e9)-(14-step)*2_000_000))
    measured=np.repeat(np.array([[r[k] for k in ('position','velocity','acceleration','joint_effort','actuator_force')] for r in rows]),15,axis=0)
    reference=np.repeat(np.array([[r[k] for k in ('reference','reference_velocity','reference_acceleration')] for r in rows]),15,axis=0)
    return SimpleNamespace(count=len(times),drops=0,times=np.array(times),measured=measured,reference=reference)


def evaluate30(rows,actions,history):
    return motion_course_oracle(rows,actions,{'stationary_velocity_rad_s':.001,'stationary_acceleration_rad_s2':.01,
        'tracking_error_rad':.01,'owner_period_approval_sha256':OWNER_30_APPROVAL},history,period_ns=30_000_000,
        substeps=trace30(rows),actuator_ids=np.arange(14),
        reference_limits={k:np.ones(14) for k in ('velocity','acceleration','jerk')})


def test_approved_30ms_keeps_motion_and_ten_second_coverage():
    rows,actions,history,_,_=ideal(30_000_000)
    checks,evidence=evaluate30(rows,actions,history)
    assert all(checks.values()),[k for k,v in checks.items() if not v]
    assert evidence['criterion']['minimum_course_samples']==334
    assert evidence['criterion']['maximum_record_gap_ns']==40_000_000
    assert evidence['criterion']['source_lifetime_ns']==200_000_000
    assert evidence['criterion']['slow_position_p95_m']==.015


@pytest.mark.parametrize('extra,valid',[(10_000_000,True),(10_000_001,False)])
def test_30ms_report_cadence_exact_boundary(extra,valid):
    rows,actions,history,_,_=ideal(30_000_000)
    trace30(rows)
    rows[-1]['owner_cycle_started_ns']+=extra
    assert evaluate30(rows,actions,history)[0]['course_record_cadence'] is valid


def test_acquisition_phase_may_move_but_original_gap_is_reported():
    from motion_course_oracles import cadence_oracle,course_criteria,CADENCE_APPROVAL
    rows,_,_,_,_=ideal(30_000_000);trace=trace30(rows)
    # Same complete owner cycles; final acquisition moves by 12ms.
    rows[-1]['time_ns']+=12_000_000;trace.times[-15:,0]+=12_000_000
    criteria=course_criteria({'owner_period_approval_sha256':OWNER_30_APPROVAL},30_000_000)
    checks,evidence=cadence_oracle(rows,criteria,trace,np.arange(14))
    assert all(checks.values())
    assert evidence['maximum_actual_acquisition_gap_ns']==42_000_000
    assert evidence['legacy_acquisition_cadence_pass'] is False
    assert criteria['cadence_approval_sha256']==CADENCE_APPROVAL


@pytest.mark.parametrize('fault',['missing_row','missing_step','drop','repeated_acquisition','shifted_block',
    'sample_time','simulation_time','position','velocity','acceleration','effort','force','reference','no_trace','no_start'])
def test_approved_cadence_requires_complete_actual_physics_and_exact_final_binding(fault):
    from motion_course_oracles import cadence_oracle,course_criteria
    rows,_,_,_,_=ideal(30_000_000);trace=trace30(rows)
    if fault=='missing_row':del rows[200]
    elif fault=='missing_step':trace.count-=1
    elif fault=='drop':trace.drops=1
    elif fault=='repeated_acquisition':rows[-1]['time_ns']=rows[-2]['time_ns']
    elif fault=='shifted_block':rows[-1]['owner_cycle_started_ns']=trace.times[-1,0]
    elif fault=='sample_time':rows[-1]['time_ns']+=1
    elif fault=='simulation_time':rows[-1]['simulation_time_s']+=.002
    elif fault in ('position','velocity','acceleration'):rows[-1][fault][0]=.00001
    elif fault=='effort':rows[-1]['joint_effort'][0]=.001
    elif fault=='force':rows[-1]['actuator_force'][0]=.001
    elif fault=='reference':rows[-1]['reference'][0]=.001
    elif fault=='no_trace':trace=None
    elif fault=='no_start':del rows[-1]['owner_cycle_started_ns']
    checks,_=cadence_oracle(rows,course_criteria({'owner_period_approval_sha256':OWNER_30_APPROVAL},30_000_000),trace,np.arange(14))
    assert not all(checks.values())


@pytest.mark.parametrize('period,approval',[(30_000_000,None),(30_000_000,'0'*64),(40_000_000,OWNER_30_APPROVAL),(True,OWNER_30_APPROVAL)])
def test_course_refuses_unapproved_period_or_approval(period,approval):
    from motion_course_oracles import course_criteria
    with pytest.raises(ValueError):course_criteria({'owner_period_approval_sha256':approval},period)
