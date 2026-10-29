from pathlib import Path
from types import SimpleNamespace as NS
import copy,sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from rhoda_readback import joint_checks,interval_checks,rest_observation,target_observations,SUPERSEDED

def fixture():
 plant=NS(body_qids=np.arange(20),body_dofs=np.arange(20),body_actuators=np.arange(20),wheel_actuators=np.arange(20,23),wheel_dofs=np.arange(20,23),body_jids=np.arange(20),model=NS(mj=NS(jnt_range=np.array([[-1.,1.]]*20))))
 body=NS(lower=np.full(20,-.9),upper=np.full(20,.9),reference_velocity=np.full(20,.7),array=lambda n:np.full(20,1.2 if n=='velocity' else 100.))
 dynamics=NS(wheels=NS(velocity_rad_s=10.,reference_velocity_rad_s=8.,effort_nm=5.5),root=NS(linear_velocity_m_s=.25,angular_velocity_rad_s=.4))
 r=dict(physics_revision=1,body_measured=np.zeros((4,20)),body_reference=np.zeros((3,20)),wheel_measured=np.zeros((4,3)),wheel_reference=np.zeros((3,3)),qpos=np.zeros(30),qvel=np.zeros(29),actuator_force=np.zeros(23),flags={'acquired_support_enabled':False})
 return r,plant,body,dynamics

def test_removed_tracking_acceleration_and_reserve_are_not_new_gates():
 r,p,b,d=fixture();r['body_measured'][0,0]=r['qpos'][0]=.95;r['body_reference'][0,0]=-.8;r['body_measured'][2]=1e9;r['body_reference'][2]=1e9
 checks=joint_checks([r],p,b,d);assert all(checks.values());assert 'body_tracking' not in checks and 'numeric_braking_internal_joint_reserves' in SUPERSEDED
@pytest.mark.parametrize('kind',['position','velocity','torque','reference_position','reference_velocity','wheel_velocity','wheel_torque','nonfinite'])
def test_current_joint_constraints_reject_each_corruption(kind):
 r,p,b,d=fixture();r['flags']['acquired_support_enabled']=True
 if kind=='position':r['body_measured'][0,0]=r['qpos'][0]=1.001
 elif kind=='velocity':r['body_measured'][1,0]=r['qvel'][0]=1.201
 elif kind=='torque':r['body_measured'][3,0]=r['actuator_force'][0]=100.01
 elif kind=='reference_position':r['body_reference'][0,0]=.901
 elif kind=='reference_velocity':r['body_reference'][1,0]=.701
 elif kind=='wheel_velocity':r['wheel_measured'][1,0]=r['qvel'][20]=10.01
 elif kind=='wheel_torque':r['wheel_measured'][3,0]=r['actuator_force'][20]=5.51
 else:r['qpos'][0]=np.nan
 assert not all(joint_checks([r],p,b,d).values())
def test_original200ms_fence_is_strict_and_receipt_cannot_renew_it():
 a=dict(group='left',mode='pursuit',source=dict(original_ns=0,earliest_ns=0,latest_ns=0,proof_expires_ns=1_000_000_000),deadline_ns=200_000_000)
 row=dict(physics_revision=1,original_ns=201_000_000,authority=[a],operation={'phase':'enabled'},flags={'owner_support_enabled':False},owner_cycle_index=1)
 checks,_=interval_checks([row],[np.array([0,197_000_000,198_000_000,1,201_000_000])],[]);assert not checks['every_authorized_interval_original200ms']
 a['source']['earliest_ns']=1;a['deadline_ns']=200_000_001;checks,_=interval_checks([row],[np.array([0,197_000_000,198_000_000,1,201_000_000])],[]);assert checks['every_authorized_interval_original200ms']
def test_rest_observation_has_no_old800ms_deadline_or_travel_gate():
 rows=[]
 for i in range(70):
  m=np.zeros((4,20));m[0]=.5
  rows.append(dict(original_ns=2_000_000_000+i*2_000_000,simulation_time_s=2+i*.002,body_measured=m,body_reference=np.zeros((3,20))))
 r=rest_observation(rows,0,slice(0,7),slice(0,7));assert r['continuous100ms_rest_observed'] and r['response_ns']>800_000_000 and not r['guaranteed_time_or_distance']
def test_missing_rejection_event_does_not_fabricate_Hold_pass():
 c,d=target_observations([],[],['left:target_pose_jump']);assert c=={'target_rejection_left_target_pose_jump':False}

def rejection_fixture():
 source=dict(original_ns=100,earliest_ns=100,latest_ns=100,proof_expires_ns=300_000_000)
 event=dict(kind='target_rejection',side='left',reason='target_pose_jump',now_ns=1000,physics_revision=1,sample_ns=500,source=source,stamp={'session_epoch':'test'},detail=dict(channel='left',source_original_ns=100,position_limit_m=.2,orientation_limit_rad=1.5,velocity_limit_m_s=2.,source_clock_rate_bound_ppm=100,position_delta_m=.21))
 rows=[dict(physics_revision=1,original_ns=500,authority=[dict(group='left',mode='pursuit')]),dict(physics_revision=2,original_ns=1500,authority=[dict(group='left',mode='braking')])]
 return rows,event

def test_exact_source_bound_jump_rejection_and_local_Hold_are_nonvacuous():
 rows,event=rejection_fixture();c,_=target_observations(rows,[{'kind':'minimal_runtime_event','event':event}],['left:target_pose_jump']);assert all(c.values())
 event['physics_revision']=99;c,_=target_observations(rows,[event],['left:target_pose_jump']);assert not any(c.values())

def test_reason_label_or_wrong_threshold_never_substitutes_for_rejection_evidence():
 rows,event=rejection_fixture();event['detail']['position_delta_m']=.19;c,_=target_observations(rows,[event],['left:target_pose_jump']);assert not any(c.values())
 event['detail']['position_delta_m']=.21;event['detail']['position_limit_m']=.3;c,_=target_observations(rows,[event],['left:target_pose_jump']);assert not any(c.values())

def test_declared_roundoff_preserves_exact_excess_but_rejects_beyond_tolerance():
 r,p,b,d=fixture();r['body_reference'][1,0]=np.nextafter(.7,np.inf);detail={};checks=joint_checks([r],p,b,d,observations=detail);assert checks['body_reference_velocity'] and detail['maximum_reference_velocity_excess']>0
 r['body_reference'][1,0]=.7+1.1e-9;assert not joint_checks([r],p,b,d)['body_reference_velocity']
 r['body_reference'][1,0]=0;r['flags']['acquired_support_enabled']=True;r['body_measured'][3,0]=r['actuator_force'][0]=100+1.1e-8;assert not joint_checks([r],p,b,d)['body_effort']

def test_clear_or_unmeasured_collision_never_proves_measured_SoftStop():
 from rhoda_readback import collision_response
 checks,_=collision_response([],[],expect=True);assert not checks['measured_collision_local_supported_SoftStop']

@pytest.mark.parametrize('age,accepted',[(247_999_999,True),(248_000_000,False)])
def test_supported_interval_checks_feedback_horizon_even_without_pursuit(age,accepted):
 prior=1_000_000_000;fence=prior+age
 row=dict(physics_revision=1,original_ns=fence+1_000_000,authority=[],operation={'phase':'enabled'},flags={'owner_support_enabled':True},owner_cycle_index=1)
 checks,_=interval_checks([row],[np.array([0,prior,fence,1,row['original_ns']])],[])
 assert checks['all_original_boundaries_and_feedback250ms'] is accepted


def async_fixture():
 import hashlib
 q=np.array([0.,0.,0.,1.,0.,0.,0.]);sample=1_000_000_000
 original=dict(physics_revision=1,original_ns=sample,qpos=q,authority=[])
 row=dict(physics_revision=2,original_ns=sample+45_000_000,qpos=q,authority=[dict(mode='pursuit')])
 snapshot=dict(revision=1,sample_ns=sample,qpos_sha256=hashlib.sha256(q.astype('<f8').tobytes()).hexdigest())
 checked=dict(identity='epoch:1',snapshot=snapshot,started_ns=sample+100,finished_ns=sample+1000,received_ns=sample+2000,
  coverage_deadline_ns=sample+80_000_000,result=dict(accepted=True,reason='clear',snapshot='measured'))
 gate=dict(first_revision=1,final_revision=2,original_ns=sample+3000,coverage_deadline_ns=sample+80_000_000,
  coverage=dict(hold=False,sample_ns=sample,revision=1,coverage_deadline_ns=sample+80_000_000,result=checked['result']),
  monitor=dict(latest_checked=checked,monitor_epoch='epoch',first_failure=None,latched_reason=None,model_identity='model',configuration_identity='config'))
 return [original,row],{2:(1,sample,sample+40_000_000)},[gate]

def test_async_coverage_joins_original_state_and_horizon():
 from rhoda_readback import async_collision_checks
 rows,b,g=async_fixture();values,detail=async_collision_checks(rows,b,g,'model','config');assert values==[True]
 assert detail['max_original_horizon_age_ns']==42_000_000 and not detail['collision_free_guarantee']

@pytest.mark.parametrize('damage',['receipt_renewal','boundary','wrong_state','failure_overwritten','epoch','identity','future_receipt'])
def test_async_coverage_rejects_missing_or_retimed_evidence(damage):
 from rhoda_readback import async_collision_checks
 rows,b,g=async_fixture();gate=g[0]
 if damage=='receipt_renewal':gate['coverage_deadline_ns']+=1000
 elif damage=='boundary':b[2]=(1,1_000_000_000,1_078_000_000)
 elif damage=='wrong_state':rows[0]['qpos'][0]=.01
 elif damage=='failure_overwritten':gate['monitor']['first_failure']={'identity':'epoch:0'}
 elif damage=='epoch':gate['monitor']['monitor_epoch']='other'
 elif damage=='identity':gate['monitor']['configuration_identity']='other'
 else:gate['monitor']['latest_checked']['received_ns']=1_010_000_000
 assert async_collision_checks(rows,b,g,'model','config')[0]==[False]


def test_new_reference_original_identity_is_kept_without_an80ms_lag_certificate():
 from rhoda_readback import original_commit_checks,LAG_SUPERSEDED
 original=dict(source_original_ns=0,earliest_ns=0,latest_ns=0,proof_expires_ns=1_000_000_000,received_ns=1)
 newer=dict(original,source_original_ns=110_000_000,earliest_ns=110_000_000,latest_ns=110_000_000,received_ns=110_000_001)
 source=dict(original_ns=0,earliest_ns=0,latest_ns=0,proof_expires_ns=1_000_000_000)
 row=dict(original_ns=120_000_000,operation={'phase':'enabled'},authority=[dict(group=s,mode='pursuit',source=source.copy())for s in ('left','right')])
 goals={s:[original,newer]for s in ('left','right')};checks,details=original_commit_checks([row],goals)
 assert all(checks.values())and details['left']['maximum_observed_newest_input_lag_ns']>80_000_000
 assert details['left']['lag_limit']is None and all(k in SUPERSEDED for k in LAG_SUPERSEDED)
 row['authority'][0]['source']['earliest_ns']=1
 checks,_=original_commit_checks([row],goals);assert not checks['left_every_new_reference_exact_admitted_original']and checks['right_every_new_reference_exact_admitted_original']


def test_continuity_fraction_margin_keeps_individual_dip_limit_and_legacy_default():
 from qualify_record import continuity
 course={'samples':[{'time_s':i/60,'goals':{'left':{'position':[.2*i/60,0,0]}}}for i in range(1021)]}
 rows=[dict(source_time_bounds_s=[.4+i*.04,.44+i*.04],wall_ns=40_000_000,measured_wall_speed_m_s=.03 if i<360 and i%40==0 else .2)for i in range(400)]
 legacy,_=continuity(rows,course,'left');current,_=continuity(rows,course,'left',fraction_limit=.03)
 assert not legacy['checks']['low_speed_fraction_at_most2pct']
 assert all(current['checks'].values())and current['fraction_limit']==.03
 for i in range(10,17):rows[i]['measured_wall_speed_m_s']=.03
 current,_=continuity(rows,course,'left',fraction_limit=.03)
 assert not current['checks']['low_speed_maximum250ms']
