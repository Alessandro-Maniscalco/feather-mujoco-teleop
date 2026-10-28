"""Focused independent evidence corruption and course semantics checks."""
from pathlib import Path
import copy,json,sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from qualification_course import controls,posture,validate
from qualify_record import endpoint_fit,continuous_window,continuity,demand_curve,media_checks

def test_cli_missing_originals_reports_incomplete_without_secondary_exception(tmp_path,monkeypatch):
    import qualify_record
    def absent(*_):raise FileNotFoundError('originals absent')
    monkeypatch.setattr(qualify_record,'analyze',absent)
    output=tmp_path/'report.json'
    monkeypatch.setattr(sys,'argv',['qualify_record.py',str(tmp_path),'--candidate',str(tmp_path),'--course',str(tmp_path/'course'),'--browser',str(tmp_path),'--output',str(output)])
    assert qualify_record.main()==1
    report=json.loads(output.read_text())
    assert report['verdict']=='Incomplete' and report['g1_admission'] is False and report['error']=='originals absent'


def linear_course():
    return dict(samples=[dict(time_s=i/60,goals={side:dict(position=[i/300,0,0],orientation=[0,0,0,1]) for side in ('left','right')}) for i in range(1921)])


def test_source_has_direct_signed_sticks_and_three_recenter_pulses():
    rows=[controls(i/60) for i in range(1921)]
    assert all(not r['l3'] and not r['r3'] for r in rows)
    assert all(any(r['left_stick'][k]>0 for r in rows) and any(r['left_stick'][k]<0 for r in rows) for k in (0,1))
    assert any(r['right_stick'][1]>0 for r in rows) and any(r['right_stick'][1]<0 for r in rows)
    assert sum(r['x'] and (i==0 or not rows[i-1]['x']) for i,r in enumerate(rows))==3


def test_held_terminal_source_is_constant_for_six_seconds():
    q=np.zeros(20)
    assert all(np.array_equal(posture(q,t),posture(q,26)) for t in (26,27,30,32))
    assert controls(26)==controls(32)


def test_source_sample_gap_or_click_cannot_validate():
    course=linear_course();course.update(schema='minimal-qualification-course-v1',duration_s=32.,source_hz=60)
    for row in course['samples']:row.update(controls(row['time_s']))
    assert validate(course)
    broken=copy.deepcopy(course);broken['samples'].pop(20)
    with pytest.raises(ValueError,match='complete_source'):validate(broken)
    broken=copy.deepcopy(course);broken['samples'][20]['r3']=True
    with pytest.raises(ValueError,match='direct_sticks'):validate(broken)


def test_fit_uses_both_clock_endpoints_without_midpoint():
    times=np.arange(0,5_000_000_001,20_000_000,dtype=np.int64)
    points=np.c_[np.sin((times/1e9-.12)*2),np.zeros(len(times)),np.zeros(len(times))]
    goals=[dict(earliest_ns=i,latest_ns=i+20_000_000,position=[np.sin(i/1e9*2),0,0]) for i in range(500_000_000,4_000_000_001,20_000_000)]
    fits=endpoint_fit(times,points,goals)
    assert abs(fits['earliest_ns']['delay_ns']-120_000_000)<=1_000_000
    assert abs(fits['latest_ns']['delay_ns']-100_000_000)<=1_000_000


def test_fit_does_not_hide_over350ms_lag():
    times=np.arange(0,5_000_000_001,20_000_000,dtype=np.int64);points=np.c_[np.sin((times/1e9-.42)*2),np.zeros(len(times)),np.zeros(len(times))]
    goals=[dict(earliest_ns=i,latest_ns=i,position=[np.sin(i/1e9*2),0,0]) for i in range(500_000_000,4_000_000_001,20_000_000)]
    assert endpoint_fit(times,points,goals)['earliest_ns']['delay_ns']>=350_000_000


def test_settling_requires_both_wall_and_simulation_continuity():
    wall=np.arange(7,dtype=np.int64)*100_000_000;sim=np.arange(7)*.002;good=np.ones(7,dtype=bool)
    assert continuous_window(wall,sim,good,.5) is None
    assert continuous_window(wall,np.arange(7)*.1,good,.5)==(0,5)
    good[3]=False
    assert continuous_window(wall,np.arange(7)*.1,good,.5) is None


def test_continuity_uses_fixed350ms_onset_and_uncertain_full_interval():
    course=linear_course();t,speed,ready=demand_curve(course,'left')
    assert not ready[20] and ready[21]
    rows=[dict(source_time_bounds_s=[i*.04,(i+1)*.04],wall_ns=40_000_000,measured_wall_speed_m_s=.2) for i in range(250)]
    result,originals=continuity(rows,course,'left');assert all(result['checks'].values());assert not originals[8]['eligible'] and originals[9]['eligible']
    wide=copy.deepcopy(rows);wide[100]['source_time_bounds_s']=[-.1,4.04]
    _,originals=continuity(wide,course,'left');assert not originals[100]['eligible']


def test_continuity_preserves_stall_duration_and_fraction():
    rows=[dict(source_time_bounds_s=[i*.04,(i+1)*.04],wall_ns=40_000_000,measured_wall_speed_m_s=0 if 100<=i<103 else .2) for i in range(250)]
    result,originals=continuity(rows,linear_course(),'left');assert result['longest_below20pct_ns']==120_000_000;assert result['checks']['low_speed_maximum250ms'];assert len(originals)==len(rows)


def test_unknown_media_originals_cannot_pass():
    markers={k:dict(original_ns=v) for k,v in [('ready',0),('motion_start',1_000_000_000),('motion_end',33_000_000_000),('end',40_000_000_000)]}
    checks,_=media_checks([],markers);assert not all(checks.values());assert not checks['every_draw_binds_original_capture']


def test_clock_intersections_reject_conflict_and_missing_coverage():
    from qualify_record import map_original
    class Proof:
        def __init__(self,bounds):self.value=bounds
        def bounds(self,stamp,now):return self.value
    with pytest.raises(ValueError,match='coverage_missing'):map_original(1,[])
    with pytest.raises(ValueError,match='intersections_conflict'):map_original(1,[(Proof((2,3)),10),(Proof((4,5)),10)])
    assert map_original(1,[(Proof((2,5)),10),(Proof((3,4)),10)])==(3,4)


def test_two_percent_continuity_fraction_is_independent_of_longest_stall():
    rows=[dict(source_time_bounds_s=[i*.04,(i+1)*.04],wall_ns=40_000_000,measured_wall_speed_m_s=0 if i%10==0 else .2) for i in range(250)]
    report,_=continuity(rows,linear_course(),'left')
    assert report['checks']['low_speed_maximum250ms']
    assert not report['checks']['low_speed_fraction_at_most2pct']


def test_interval_freshness_and_collision_bind_exact_original_reference():
    from qualify_record import interval_collision_checks
    origin=1_000_000_000;source=dict(earliest_ns=origin-10_000_000,latest_ns=origin-5_000_000,proof_expires_ns=origin+1_000_000_000)
    samples=[];boundaries=[];events=[]
    for i in range(1,41):
        samples.append(dict(physics_revision=i,original_ns=origin+i*2_000_000,owner_cycle_index=(i-1)//20,flags=dict(owner_support_enabled=True),operation=dict(phase='enabled'),authority=[dict(mode='pursuit',source=source,deadline_ns=source['earliest_ns']+200_000_000)],body_reference=np.zeros((3,20))))
        boundaries.append([i-1,origin+(i-1)*2_000_000,origin+(i-1)*2_000_000+100_000,i,origin+i*2_000_000])
    for revision in (0,20):events.append(dict(kind='minimal_collision_sample',revision=revision,sample_ns=origin+revision*2_000_000,checked_ns=origin+revision*2_000_000+10_000,reference=[0.]*20,result=dict(accepted=True,reason='clear',snapshot='next_reference',elapsed_ns=100_000)))
    checks,_=interval_collision_checks(samples,boundaries,events);assert all(checks.values())
    corrupt=copy.deepcopy(events);corrupt[0]['reference'][0]=.1
    checks,_=interval_collision_checks(samples,boundaries,corrupt);assert not checks['every_supported_cycle_measured_next_reference_snapshot']
    corrupt=copy.deepcopy(boundaries);corrupt[0][0]=-1
    checks,_=interval_collision_checks(samples,corrupt,events);assert not checks['all_original_boundaries_and_feedback250ms']
    source['earliest_ns']=origin-300_000_000
    checks,_=interval_collision_checks(samples,boundaries,events);assert not checks['every_authorized_interval_original200ms']


def test_display_frame_string_and_capture_dict_have_exact_same_key():
    from qualify_record import frame_key
    assert frame_key('["epoch",42,"profile"]')==frame_key(dict(epoch='epoch',frame_id=42,profile_hash='profile'))


def test_exact_vectorized_clock_bounds_match_every_scalar_intersection(monkeypatch):
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'candidate/src'))
    from teleop_v2.transport import ClockProof
    from qualify_record import map_many,map_original
    proofs=[(ClockProof('robot',-1_000_000,-900_000,2_000_000_000,3_000_000_000,100),2_500_000_000),(ClockProof('robot',-980_000,-920_000,2_100_000_000,3_100_000_000,100),2_600_000_000)]
    stamps=np.array([1_900_000_000,2_000_000_000,2_200_000_000],dtype=np.int64)
    assert np.array_equal(map_many(stamps,proofs),np.array([map_original(s,proofs) for s in stamps]))


def test_frozen_grab_mapping_is_checked_from_original_acquisition(monkeypatch):
    from types import SimpleNamespace
    import teleop_v2.transport as transport
    from qualify_record import mapping_checks
    wire=SimpleNamespace(source_time_ns=200,channel='left',position=[1.2,2.4,3.6],orientation=[0,0,0,1])
    monkeypatch.setattr(transport,'decode_intent',lambda raw:wire)
    actions=[dict(kind='action',ack=dict(accepted=True),raw_hex=json.dumps(dict(action_type='begin_grab',action_id='grab',source_time_ns=100)).encode().hex()),dict(kind='intent',admitted=True,raw_hex='01')]
    browser=[dict(translation_gain=2.,attachment=[0,0,0],samples=[dict(source_ns='200',controllers=dict(left=dict(pose=dict(position=[.1,.2,.3],orientation=[0,0,0,1]))))],grant_bindings=[dict(action_id='grab',side='left',observed_ns='999',anchor=dict(position=[1,2,3],orientation=[0,0,0,1]),controller_anchor=dict(position=[0,0,0],orientation=[0,0,0,1]),rotation_bx=np.eye(3).tolist())])]
    checks,detail=mapping_checks(actions,browser);assert all(checks.values());assert detail['compared_intents']==1
    wire.position[0]+=.01
    checks,_=mapping_checks(actions,browser);assert not all(checks.values())


def test_signed_brake_keeps_deceleration_and_interior_reversal_extrema():
    from qualify_record import signed_brake_displacements
    lo,hi=signed_brake_displacements(np.array([.913839958534377,0.]),np.array([-8.,-4.]),np.array([8.,4.]),np.array([320.,160.]))
    assert hi[0]<.08 and lo[0]<0 and hi[1]>0 and lo[1]<0
    # Integrate an independently sampled cancellation and brake to detect roots.
    v0,a0,J=.01,-4.,160.;tc=abs(a0)/J
    tt=np.linspace(0,tc,10001);xx=v0*tt+a0*tt**2/2+J*tt**3/6
    low,high=signed_brake_displacements(v0,a0,4.,J)
    assert low<=min(xx) and high>=max(xx)
    assert high>0 # An interior positive maximum before reversing is retained.


def test_passive_park_requires_original_measurement_and_zero_actual_force():
    from types import SimpleNamespace
    from qualify_record import passive_park_record
    plant=SimpleNamespace(park_position=np.zeros(20));body=SimpleNamespace(tracking_error=np.ones(20)*.002)
    m=np.zeros((4,20));m[1,0]=.0001;m[2,0]=.003
    row=dict(body_measured=m,body_reference=m[:3].copy(),flags=dict(acquired_support_enabled=False,owner_support_enabled=False),actuator_force=np.zeros(23))
    assert passive_park_record(row,plant,body)
    bad=copy.deepcopy(row);bad['actuator_force'][0]=.001
    assert not passive_park_record(bad,plant,body)
    bad=copy.deepcopy(row);bad['body_reference'][2,0]=0
    assert not passive_park_record(bad,plant,body)
    bad=copy.deepcopy(row);bad['body_measured'][1,0]=.003;bad['body_reference']=bad['body_measured'][:3].copy()
    assert not passive_park_record(bad,plant,body)


def test_held_goals_use_original_source_not_received_time():
    from qualify_record import held_source_goals
    class Proof:
        def bounds(self,stamp,now):return stamp,stamp
    goals=[dict(earliest_ns=25_990_000_000,received_ns=26_020_000_000),dict(earliest_ns=26_010_000_000,received_ns=26_040_000_000)]
    assert held_source_goals(goals,[(Proof(),40_000_000_000)],0,26)==[goals[1]]


def test_witness_reuse_keeps_exact_capture_draw_and_adopted_state(monkeypatch):
    from types import SimpleNamespace
    from dataclasses import asdict
    from teleop_v2.transport import ClockProof
    import teleop_v2.transport as transport
    from qualify_record import witness_checks
    ref=dict(epoch='e',frame_id=1,profile_hash='p')
    wire=SimpleNamespace(frame_epoch='e',frame_id=1,profile_hash='p',presented_ns=150,source_time_ns=160,presentation_valid_until_ns=1000,state_binding=(0,1,0))
    monkeypatch.setattr(transport,'decode_intent',lambda _:wire)
    capture=dict(reference=ref,source=dict(clock_epoch='local-monotonic',original_ns=100),base_world=np.eye(4).tolist(),wrists_world=[(s,[0,0,0],np.eye(3).ravel().tolist()) for s in ('left','right')])
    samples=[dict(original_ns=100,base_world=np.r_[np.zeros(3),np.eye(3).ravel()],wrists_world=np.array([np.r_[np.zeros(3),np.eye(3).ravel()]]*2))]
    browser=[dict(captures=[dict(capture=capture)],draws=[dict(displayed=True,reference=ref,finished_ns=140)])]
    actions=[dict(kind='clock_proof',proof=asdict(ClockProof('x',0,0,0,1000,0))),dict(kind='intent',admitted=True,received_ns=200,raw_hex='00',state_witness_adopted=True,presentation_witness_adopted=False)]
    checks,_=witness_checks(samples,actions,browser,[])
    assert all(checks.values())
    broken=copy.deepcopy(browser);broken[0]['draws'][0]['finished_ns']=151
    checks,_=witness_checks(samples,actions,broken,[])
    assert not checks['every_admitted_state_presentation_witness']
    broken=copy.deepcopy(actions);broken[1]['state_witness_adopted']=False
    checks,_=witness_checks(samples,broken,browser,[])
    assert not checks['every_admitted_state_presentation_witness']


def test_signed_brake_matches_independent_production_phase_samples():
    from qualify_record import signed_brake_displacements
    from teleop_v2.motion import JointState,BrakeTrajectory
    from types import SimpleNamespace
    rng=np.random.default_rng(159)
    for _ in range(5):
        v=rng.uniform(-.6,.6,20);a=rng.uniform(-4,4,20);A=np.ones(20)*4;J=np.ones(20)*160
        p=SimpleNamespace(names=range(20),reference_acceleration=A,reference_jerk=J,motion_velocity=np.ones(20)*2,max_brake_time=np.ones(20)*10,max_brake_travel=np.ones(20)*10)
        trajectory=BrakeTrajectory(JointState.create(np.zeros(20),v,a),p)
        lo,hi=signed_brake_displacements(v,a,A,J)
        points=np.array([trajectory.sample(t).position for t in np.linspace(0,trajectory.duration,501)])
        assert np.all(points>=lo-1e-12) and np.all(points<=hi+1e-12)
        assert np.max(np.minimum(abs(points-lo),abs(points-hi)).min(axis=0))<2e-4


def test_longer_turn_sources_preserve_held_goal_and_original_32s_budget():
    assert controls(13.5)['left_stick'][0]==.65
    assert controls(14.8)['left_stick'][0]==.65
    assert controls(19)['left_stick'][0]==-.65
    assert controls(20.3)['left_stick'][0]==-.65
    assert controls(26)==controls(32)


def test_original_signed_head_reserve_violation_is_not_waived():
    from qualify_record import signed_brake_displacements
    low,high=signed_brake_displacements(.9296744845571048,-7.485453244460938,8.,800.)
    assert abs(float(high)-.0629790301848118)<1e-12
    margin=1.3788101090755203-1.3158258865970431-high-.002
    assert margin<-.00199


@pytest.mark.parametrize("stall_ns,allowed",[(250_000_000,True),(250_000_001,False)])
def test_approved250ms_continuity_boundary_and_original_duration(stall_ns,allowed):
    rows=[dict(source_time_bounds_s=[.4+i*.04,.44+i*.04],wall_ns=40_000_000,measured_wall_speed_m_s=.2)for i in range(250)]
    rows[100].update(wall_ns=stall_ns,measured_wall_speed_m_s=0.)
    report,originals=continuity(rows,linear_course(),'left',fraction_limit=.03)
    assert report['checks']['low_speed_maximum250ms'] is allowed
    assert report['longest_below20pct_ns']==stall_ns
    assert originals[100]['wall_ns']==stall_ns
    assert report['checks']['low_speed_fraction_at_most3pct']
