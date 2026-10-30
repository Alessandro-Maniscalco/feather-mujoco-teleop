import copy
import numpy as np
import pytest
from rhoda_readback import interval_checks, async_collision_checks
from test_rhoda_periodic_collision_regression import fixture


def test_monitor_hold_without_gates_is_not_ordinary_pursuit():
    rows, bounds, events = fixture(accepted=False, monitor_sample=True)
    rows[0]['authority'][0]['mode'] = 'hold'
    assert interval_checks(rows, bounds, events)[0]['periodic_collision_original_sample_binding'] is True


def test_monitor_pursuit_without_gate_is_missing_and_fails():
    rows, bounds, events = fixture(monitor_sample=True)
    assert interval_checks(rows, bounds, events)[0]['periodic_collision_original_sample_binding'] is False


@pytest.mark.parametrize('accepted,expected',[(True,True),(False,False)])
def test_gateless_park_pursuit_requires_measured_clear_coverage(accepted,expected):
    rows, bounds, events = fixture(accepted=accepted, phase='parking')
    assert interval_checks(rows, bounds, events)[0]['periodic_collision_original_sample_binding'] is expected


def recovery():
    t=1_000_000_000
    row=dict(physics_revision=2, authority=[dict(mode='pursuit')], operation=dict(phase='enabled'))
    src=dict(clock_epoch='xr',earliest_ns=t,latest_ns=t+1_000_000,proof_expires_ns=t+300_000_000,original_ns=t)
    gate=dict(first_revision=1,final_revision=2,original_ns=t+2_000_000,collision_recovery=True,
              recovery_y_source=src,coverage_deadline_ns=t+200_000_000,
              monitor={'max_coverage_age_ns':120_000_000})
    return [row], {2:(1,t,t+10_000_000)}, [gate]


def test_recorded_explicit_recovery_binds_held_y_horizon_without_clear_coverage():
    assert async_collision_checks(*recovery())[0] == [None]


@pytest.mark.parametrize('damage',['missing_source','late_source','deadline','expired','proof_expired','ambiguous_flag','missing_gate'])
def test_recovery_does_not_bypass_missing_or_expired_originals(damage):
    rows,bounds,gates=recovery(); g=gates[0]
    if damage=='missing_source': g['recovery_y_source']=None
    elif damage=='late_source': g['recovery_y_source']['latest_ns']=g['original_ns']+1
    elif damage=='deadline': g['coverage_deadline_ns']+=1
    elif damage=='expired': bounds[2]=(1,1_000_000_000,1_198_000_000)
    elif damage=='proof_expired': g['recovery_y_source']['proof_expires_ns']=1_011_000_000;g['coverage_deadline_ns']=1_011_000_000
    elif damage=='ambiguous_flag':
        g['collision_recovery']=None
        g['coverage']={'hold':True}
        g['monitor']['latest_checked']=None
    elif damage=='missing_gate': gates.clear()
    assert async_collision_checks(rows,bounds,gates)[0] == [False]


@pytest.mark.parametrize('accepted,expected',[(True,True),(False,False)])
def test_async_park_pursuit_requires_measured_clear_coverage(accepted,expected):
    from test_collision_coverage120 import original_gate
    rows,bounds,gates=original_gate();rows[1]['operation']={'phase':'parking'}
    gates[0]['collision_recovery']=False;gates[0]['monitor']['latest_checked']['result']['accepted']=accepted
    assert async_collision_checks(rows,bounds,gates,'model','config')[0] == [expected]

@pytest.mark.parametrize('damage',['hazard','missing'])
def test_async_coverage_result_must_match_original_checked_result(damage):
    from test_collision_coverage120 import original_gate
    values=original_gate(); coverage=values[2][0]['coverage']
    if damage=='hazard':coverage['result']={'accepted':False,'snapshot':'measured'}
    else:del coverage['result']
    assert async_collision_checks(*values,'model','config')[0] == [False]

def test_recovery_valid_producer_witness_is_incomplete_without_original_edge_join():
    rows,bounds,_=fixture()
    row=rows[0]; t=1_000_000_000
    gate=dict(kind='collision_gate',first_revision=1,final_revision=2,original_ns=t+2_000_000,
              collision_recovery=True,coverage_deadline_ns=t+200_000_000,
              recovery_y_source=dict(clock_epoch='xr',earliest_ns=t,latest_ns=t+1_000_000,
                  proof_expires_ns=t+300_000_000,original_ns=t),
              monitor={'max_coverage_age_ns':120_000_000})
    assert interval_checks(rows,bounds,[gate])[0]['periodic_collision_original_sample_binding'] is None


def test_false_recovery_flag_cannot_exempt_an_ordinary_hazard():
    from test_collision_coverage120 import original_gate
    values=original_gate(); g=values[2][0]
    g['collision_recovery']=False; g['monitor']['latest_checked']['result']['accepted']=False
    assert async_collision_checks(*values,'model','config')[0] == [False]

def test_accepted_flag_with_hazard_reason_is_not_clear_coverage():
    from test_collision_coverage120 import original_gate
    values=original_gate();result=values[2][0]['monitor']['latest_checked']['result']
    result['reason']='collision_threshold'
    assert async_collision_checks(*values,'model','config')[0] == [False]

@pytest.mark.parametrize('age,expected',[(119_999_999,True),(120_000_000,False)])
def test_gateless_park_coverage_keeps_strict_original_age(age,expected):
    rows,bounds,events=fixture(age_ns=age,phase='parking')
    assert interval_checks(rows,bounds,events)[0]['periodic_collision_original_sample_binding'] is expected


def test_async_park_missing_gate_cannot_pass():
    from test_collision_coverage120 import original_gate
    rows,bounds,_=original_gate();rows[1]['operation']={'phase':'parking'}
    assert async_collision_checks(rows,bounds,[],'model','config')[0] == [False]
