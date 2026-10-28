"""Strict read-only owner evidence; no action, plant execution or authority."""
from copy import deepcopy
from queue import Empty
import pytest
from teleop_v2.operator_link import feedback,pack
from test_operator_link import valid_feedback,link

def value():
    v=valid_feedback();v['schema']='operator-feedback-v2'
    v['lifecycle']=dict(observed_ns=v['original_ns']+123,support_enabled=True,
        operator_enabled=True,phase='enabled',operation_generation=4,reason='measured_support_enabled')
    return v

def test_native_lane_preserves_v2_original_bytes_and_read_only_observation_join():
    peer,channels=link();v=value();raw=pack(v)
    assert peer.operator_feedback(raw)
    assert channels['view_feedback'].get_nowait()==raw
    assert feedback(raw)==v
    assert v['original_ns']<v['lifecycle']['observed_ns']
    assert v['original_ns']==2**60+123

@pytest.mark.parametrize('field', ['observed_ns','support_enabled','operator_enabled','phase','operation_generation','reason'])
def test_v2_requires_every_lifecycle_field(field):
    v=value();del v['lifecycle'][field]
    with pytest.raises(ValueError):feedback(pack(v))

@pytest.mark.parametrize('field,bad',[
    ('observed_ns',-1),('observed_ns',True),('observed_ns',1.25),
    ('support_enabled',1),('support_enabled',None),('operator_enabled',0),('operator_enabled','true'),
    ('phase','unknown'),('phase',None),('operation_generation',True),('operation_generation',-1),
    ('reason',''),('reason',None)])
def test_v2_rejects_untyped_or_invalid_lifecycle(field,bad):
    v=value();v['lifecycle'][field]=bad
    with pytest.raises((ValueError,TypeError)):feedback(pack(v))

@pytest.mark.parametrize('mutation',['extra','before_observation','missing_lifecycle','v1_with_lifecycle','v2_without_lifecycle','unsupported_schema',
    'enabled_without_support','disabled_supported','parked_supported','parking_operator_enabled','active_disabled','parked_wrong_phase','parking_wrong_phase'])
def test_v2_corruption_never_enters_native_feedback_lane(mutation):
    v=value();l=v['lifecycle']
    if mutation=='extra':l['authorization']=True
    elif mutation=='before_observation':l['observed_ns']=v['original_ns']-1
    elif mutation in ('missing_lifecycle','v2_without_lifecycle'):del v['lifecycle']
    elif mutation=='v1_with_lifecycle':v['schema']='operator-feedback-v1'
    elif mutation=='unsupported_schema':v['schema']='operator-feedback-v3'
    elif mutation=='enabled_without_support':l['support_enabled']=False
    elif mutation=='disabled_supported':v['label']='Disabled'
    elif mutation=='parked_supported':l['phase']='parked_disabled'
    elif mutation=='parking_operator_enabled':l['phase']='parking'
    elif mutation=='active_disabled':v['label']='Active';l['operator_enabled']=False
    elif mutation=='parked_wrong_phase':v['label']='Parked'
    elif mutation=='parking_wrong_phase':v['label']='Parking'
    peer,channels=link()
    assert not peer.operator_feedback(pack(v))
    with pytest.raises(Empty):channels['view_feedback'].get_nowait()

@pytest.mark.parametrize('phase,support,enabled,label',[
    ('disabled',False,False,'Disabled'),('enabled',True,True,'Active'),
    ('enabled',True,False,'Holding'),('supported_hold',True,False,'Holding'),
    ('parking',True,False,'Parking'),('parked_disabled',False,False,'Parked'),
    ('enabled',True,True,'Stopped'),('enabled',True,False,'Fault')])
def test_declared_owner_states_preserve_support_separately_from_permission(phase,support,enabled,label):
    v=value();v['label']=label;v['lifecycle'].update(phase=phase,support_enabled=support,operator_enabled=enabled)
    assert feedback(pack(v))==v

def test_legacy_v1_is_valid_but_supplies_no_lifecycle_evidence():
    v=valid_feedback();assert 'lifecycle'not in feedback(pack(v))
