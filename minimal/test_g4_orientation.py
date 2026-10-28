"""Saved complete BrowserState integration and pinned source interpolation; no model."""
from pathlib import Path
from types import SimpleNamespace as NS
import copy,importlib.util,json,os
import numpy as np
import pytest
import g4_torso as torso
import read_g4_campaign as r
from teleop_v2.mapping import quaternion_matrix
from teleop_v2.actions import decode_action,decode_ack
R=Path(__file__).resolve().parents[1]
F=json.loads(Path(__file__).with_name('g4_orientation_fixture.json').read_text())
COURSE=json.loads(Path(F['course']).read_text())

def browser():
    p=NS(course=COURSE,verify_capture=lambda c:None,advance_owner=lambda t:None,owner_source_max=None,_finalize_windows=lambda t:None,origin_ns=None,windows={})
    def origin(t):
        assert p.origin_ns is None;p.origin_ns=t
    def window(i):
        if i not in p.windows:p.windows[i]=r.WindowState(i,p.origin_ns,dict(left=0.,right=0.))
        return p.windows[i]
    p.set_motion_origin=origin;p.window=window
    return r.BrowserState(p,r.ActionEvidence(decode_action,decode_ack))

def process(rows=None):
    b=browser()
    for row in F['rows']if rows is None else rows:b.process_row(copy.deepcopy(row))
    return b

def test_complete_saved_startup_through_motion_process_rows_and_original_joins():
    b=process();assert b.row_count==23 and b.input_rows==154 and b.start_ns==2252000000
    assert b.end_ns is None # Failed actual has no terminal motion_end; never claim otherwise.
    assert b.checks['browser_history_no_loss'] and b.checks['browser_current_source_pattern'] and b.checks['browser_draw_capture_join']
    assert b.parent.windows[0].input_count>0 and b.actions.accepted
    assert len(b.torso_history)==154 and len(b.vector_segments['left'])<=2048

def test_preimage_reproduces_exact_first_orientation_failure(monkeypatch):
    spec=importlib.util.spec_from_file_location('old_g4_torso',Path(os.environ.get('TELEOP_G4_ORIENTATION_PREIMAGES',str(R/'qualification/evidence/rolling-evidence-20261026/before-torso-orientation-v12/minimal')))/'g4_torso.py');old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
    monkeypatch.setattr(torso,'goal_orientation',old.goal_orientation)
    b=browser()
    for row in F['rows'][:15]:b.process_row(copy.deepcopy(row))
    with pytest.raises(ValueError,match='original_torso_goal_orientation'):b.process_row(copy.deepcopy(F['rows'][15]))


def test_pinned_three_reference_dense_real_family_and7350s_fold_boundaries():
    expected=json.loads(Path(__file__).with_name('g4_orientation_expected.json').read_text());maximum=0.
    for item in expected['family']:
        for side in ('left','right'):
            actual=torso.goal_orientation(COURSE['motif']['samples'],side,item['phase'])
            error=np.max(abs(quaternion_matrix(actual)-quaternion_matrix(item['goals'][side]['orientation'])))
            maximum=max(maximum,error)
    assert maximum<1e-12
    for item in expected['branches']:
        rows=[dict(time_s=i/60,goals={s:dict(orientation=item['a']if i==0 else item['b'])for s in ('left','right')})for i in range(3)]
        assert np.max(abs(quaternion_matrix(torso.goal_orientation(rows,'left',item['u']/60))-quaternion_matrix(item['expected'])))<1e-12

@pytest.mark.parametrize('damage',['rotation','zero','nan','short','phase','missing_capture','mutated_capture','history_drop','epoch'])
def test_complete_saved_path_does_not_relax_malformed_binding_or_history(damage):
    rows=copy.deepcopy(F['rows']);sample=rows[15]['samples'][5]
    if damage=='rotation':sample['arm_goals']['left']['orientation'][1]+=1e-8
    elif damage=='zero':sample['arm_goals']['left']['orientation']=[0,0,0,0]
    elif damage=='nan':sample['arm_goals']['left']['orientation'][0]=float('nan')
    elif damage=='short':sample['arm_goals']['left']['orientation'].pop()
    elif damage=='phase':sample['arm_phase_ns']=str(int(sample['arm_phase_ns'])+1_000_000)
    elif damage=='missing_capture':sample['torso']['reference']['frame_id']=999999
    elif damage=='mutated_capture':rows[15]['captures'].append(copy.deepcopy(rows[15]['captures'][0]));rows[15]['captures'][-1]['capture']['base_world'][3]+=.001
    elif damage=='history_drop':rows[15]['frameHistory']['dropped']=1
    else:sample['torso']['reference']['epoch']='forged-motion-epoch'
    if damage=='history_drop':assert process(rows).checks['browser_history_no_loss'] is False
    else:
        with pytest.raises(ValueError):process(rows)

@pytest.mark.parametrize('mode',['terminal','stopped','early_terminal','missing_stop','motion_epoch'])
def test_constructed_terminal_process_row_uses_original_input_and_marker_time(mode):
    # Genuine-shaped regression appended to the real prefix, explicitly constructed.
    b=process();old=copy.deepcopy(F['rows'][-1]['samples'][-1]);old_source=int(old['source_ns']);source=old_source+20_000_000
    sample=copy.deepcopy(old);sample['source_ns']=str(source);sample['arm_phase_ns']=str(int(old['arm_phase_ns'])+20_000_000)
    sample['phase']='end_stop';sample['b']=True
    if mode=='stopped':sample.update(phase='stopped',b=False);sample['state']['stopped']=True
    if mode=='missing_stop':sample['b']=False;sample['state']['stopped']=False
    c=copy.deepcopy(b.capture_ring[r.frame_key(old['torso']['reference'])]['capture']);c['reference']['frame_id']+=100;c['reference']['epoch']='constructed-stop-epoch';c['source']['original_ns']=str(int(c['source']['original_ns'])+1)
    sample['torso'].update(reference=c['reference'],source_ns=c['source']['original_ns'])
    phase=int(sample['arm_phase_ns'])/1e9;offset=sample['torso']['height_m']-sample['torso']['baseline_m']
    for side in ('left','right'):
        pos=torso.goal_position(COURSE['motif']['samples'],side,phase);pos[2]+=offset
        sample['arm_goals'][side]=dict(position=pos.tolist(),orientation=torso.goal_orientation(COURSE['motif']['samples'],side,phase).tolist())
    # Reuse a real established proof; only source/input terminal classifications are constructed.
    row=copy.deepcopy(F['rows'][-1]);row['original_ns']=str(int(row['original_ns'])+30_000_000);row['samples']=[sample];row['captures']=[dict(received_ns=str(source-1),capture=c)];row['draws']=[];row['grant_bindings']=[];row['markers']=[];row['phase']=sample['phase']
    for name in ('frameHistory','frameRequests','clocks','session_events','http'):
        section=row[name];section['start']=section['end'];section['rows']=[]
    if mode!='motion_epoch':
        marker=copy.deepcopy(b.markers['motion_start']);marker.update(name='motion_end',original_ns=str(source+(1 if mode=='early_terminal'else-1)))
        row['markers']=[marker]
    if mode in ('terminal','stopped'):
        b.process_row(row);assert b.end_ns<source and b.torso_origin==sample['torso']['baseline_m']
    else:
        with pytest.raises(ValueError,match='original_torso_capture_order'):b.process_row(row)
