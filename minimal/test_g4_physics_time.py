"""Original binary64 progression and independent ns encoding, without a model."""
from pathlib import Path
from types import SimpleNamespace as NS
from collections import defaultdict,OrderedDict
import base64,copy,json,math,os
import numpy as np
import pytest
import read_g4_campaign as reader
from teleop_v2.body_physics_record import decode,dtype_for
FIXTURE=Path(__file__).with_name('g4_physics_time_fixture.json')

def original_pair():
    data=json.loads(FIXTURE.read_text())['original_pair']
    return data,decode(base64.b64decode(data['previous']['raw_b64'])),decode(base64.b64decode(data['current']['raw_b64']))

def consumer(previous=None):
    # Inert shape-compatible arrays isolate progression; existing reader tests
    # independently exercise actual numeric-profile checks. No plant is built.
    r=object.__new__(reader.CampaignReader)
    r.plant=NS(body_jids=np.arange(20),body_qids=np.arange(7,27),body_dofs=np.arange(6,26),
        body_actuators=np.arange(20),wheel_dofs=np.arange(26,29),wheel_actuators=np.arange(20,23),
        model=NS(mj=NS(jnt_range=np.tile([-np.inf,np.inf],(20,1)))))
    r.body=NS(lower=np.full(20,-np.inf),upper=np.full(20,np.inf),reference_velocity=np.full(20,np.inf),array=lambda _:np.full(20,np.inf))
    r.dynamics=NS(wheels=NS(velocity_rad_s=np.inf,reference_velocity_rad_s=np.inf,effort_nm=np.inf),root=NS(linear_velocity_m_s=np.inf,angular_velocity_rad_s=np.inf))
    r.pending_boundary_revision=None;r.last_physics=previous;r.previous_physics=None
    r.current_cycle_index=None;r.current_cycle_count=0;r.current_cycle_supported=False;r.current_cycle_passive=True
    r.pending_captures={};r.recent_owner=OrderedDict();r.owner_counts=defaultdict(int);r.owner_checks=defaultdict(lambda:True)
    r.browser=NS(start_ns=None,markers={});r._source_bounds=lambda _:None
    r.boundary_by_revision=OrderedDict();r.boundary_failures=[]
    return r

def test_saved_original_pair_passes_full_record_and_boundary_consumers_without_rewriting():
    data,prior,current=original_pair();r=consumer();p=data['previous'];q=data['current']
    r.record_serial=p['serial']-1;r.physics_dtype=p['stream'];r.boundary_stream_id=p['boundary']['stream']
    r.descriptor_ids={r.physics_dtype:dict(name='complete-body-physics-substeps'),r.boundary_stream_id:dict(name='minimal-interval-boundaries')}
    before=(prior['simulation_time_ns'],current['simulation_time_ns'])
    for item in (p,p['boundary'],q,q['boundary']):r._process_record(item['serial'],item['stream'],base64.b64decode(item['raw_b64']))
    assert before==(257206000000,257208000001)
    assert r.owner_counts['physics_steps']==r.owner_counts['boundaries']==2
    assert r.owner_checks['boundary_records_exact'] is True and not r.boundary_failures
    assert r.last_physics['simulation_time_ns']==before[1]

@pytest.mark.parametrize('damage',['duplicate_revision','skip_revision','regress_revision','duplicate_acquisition','regress_acquisition',
    'duplicate_sim','skip_sim','regress_sim','nextafter_sim','nan','inf','negative','ns_plus1','ns_minus1'])
def test_malformed_or_nonadvancing_originals_still_fail(damage):
    _,prior,current=original_pair();r=consumer(prior);current=copy.deepcopy(current)
    if damage=='duplicate_revision':current['physics_revision']=prior['physics_revision']
    elif damage=='skip_revision':current['physics_revision']+=1
    elif damage=='regress_revision':current['physics_revision']=prior['physics_revision']-1
    elif damage=='duplicate_acquisition':current['original_ns']=prior['original_ns']
    elif damage=='regress_acquisition':current['original_ns']=prior['original_ns']-1
    elif damage in ('ns_plus1','ns_minus1'):current['simulation_time_ns']+=1 if damage=='ns_plus1' else -1
    else:
        current['simulation_time_s']={'duplicate_sim':prior['simulation_time_s'],'skip_sim':prior['simulation_time_s']+.004,
            'regress_sim':prior['simulation_time_s']-.002,'nextafter_sim':math.nextafter(current['simulation_time_s'],math.inf),
            'nan':math.nan,'inf':math.inf,'negative':-1.}[damage]
        if math.isfinite(current['simulation_time_s']):current['simulation_time_ns']=round(current['simulation_time_s']*1e9)
    with pytest.raises(ValueError,match='strict_2ms_original_physics_advances|original_simulation_time_encoding'):r._physics_row(current)

@pytest.mark.parametrize('damage',['serial_gap','missing_boundary','duplicate_boundary','corrupt_boundary'])
def test_original_record_loss_and_boundary_fences_remain(damage):
    data,_,_=original_pair();p=data['previous'];q=data['current'];r=consumer()
    r.record_serial=p['serial']-1;r.physics_dtype=p['stream'];r.boundary_stream_id=p['boundary']['stream']
    r.descriptor_ids={r.physics_dtype:dict(name='complete-body-physics-substeps'),r.boundary_stream_id:dict(name='minimal-interval-boundaries')}
    if damage=='serial_gap':
        with pytest.raises(ValueError,match='original_record_serial_contiguous'):r._process_record(p['serial']+1,p['stream'],base64.b64decode(p['raw_b64']))
        return
    r._process_record(p['serial'],p['stream'],base64.b64decode(p['raw_b64']))
    if damage=='missing_boundary':
        with pytest.raises(ValueError,match='physics_original_must_be_followed_by_its_boundary_record'):r._process_record(p['serial']+1,p['stream'],base64.b64decode(q['raw_b64']))
    elif damage=='duplicate_boundary':
        item=p['boundary'];r._process_record(item['serial'],item['stream'],base64.b64decode(item['raw_b64']))
        with pytest.raises(ValueError,match='original_record_serial_contiguous'):r._process_record(item['serial'],item['stream'],base64.b64decode(item['raw_b64']))
    else:
        values=np.frombuffer(base64.b64decode(p['boundary']['raw_b64']),dtype='<i8').copy();values[3]+=1
        r._process_record(p['boundary']['serial'],r.boundary_stream_id,values.tobytes())
        assert r.owner_checks['boundary_records_exact'] is False and len(r.boundary_failures)==1

@pytest.mark.parametrize('damage',['integer_ns','double_nextafter','double_nan'])
def test_independent_on_wire_time_fields_cannot_be_corrupted(damage):
    data,prior,_=original_pair();r=consumer(prior);item=data['current']
    raw=np.frombuffer(base64.b64decode(item['raw_b64']),dtype=dtype_for(30,29,23)).copy()
    if damage=='integer_ns':raw['times'][0,1]+=1
    elif damage=='double_nextafter':raw['simulation_time_s'][0]=math.nextafter(float(raw['simulation_time_s'][0]),math.inf)
    else:raw['simulation_time_s'][0]=math.nan
    r.record_serial=item['serial']-1;r.physics_dtype=item['stream'];r.boundary_stream_id=item['boundary']['stream']
    r.descriptor_ids={r.physics_dtype:dict(name='complete-body-physics-substeps')}
    with pytest.raises(ValueError,match='strict_2ms_original_physics_advances|original_simulation_time_encoding'):
        r._process_record(item['serial'],item['stream'],raw.tobytes())

def test_all_7350s_rounding_boundaries_and_power_of_two_edges_with_actual_consumer():
    _,template,_=original_pair();s=0.;selected={1,2,128000,128001,128603,128604,256000,512000,1024000,2048000,3600000,3675000}
    checked=0;rounding=0;max_drift=0.
    for n in range(1,3_675_001):
        previous=s;s+=.002;delta=round(s*1e9)-round(previous*1e9)
        if delta!=2_000_000:rounding+=1
        if n not in selected and delta==2_000_000:continue
        a=dict(template,simulation_time_s=previous,simulation_time_ns=round(previous*1e9),physics_revision=n,owner_cycle_index=0)
        b=dict(template,simulation_time_s=s,simulation_time_ns=round(s*1e9),physics_revision=n+1,original_ns=template['original_ns']+1,owner_cycle_index=0)
        r=consumer(a);r._physics_row(b);assert r.last_physics['simulation_time_s']==s;checked+=1
        max_drift=max(max_drift,abs((s-n*.002)*1e9))
    assert rounding>500 and checked>=rounding and abs(s-7350.)<6e-7
    directory=os.environ.get('TELEOP_G4_PHYSICS_TIME_REPORT_DIR')
    if directory:Path(directory,'LONG_BOUNDARIES.json').write_text(json.dumps(dict(numerical_steps=3675000,actual_consumer_pairs=checked,rounding_crossings=rounding,last_original_simulation_s=s,max_selected_drift_ns=max_drift),indent=2)+'\n')
