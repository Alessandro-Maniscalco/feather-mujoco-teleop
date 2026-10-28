"""Exact retained V21 mapping failure and independent source-geometry reconstruction."""
from pathlib import Path
from types import SimpleNamespace as NS
from collections import OrderedDict
import copy,json,base64,dataclasses,math,pickle
import numpy as np
import pytest
import read_g4_campaign as reader
from teleop_v2.mapping import quaternion_matrix
from teleop_v2.transport import ClockProof,decode_intent
from teleop_v2.actions import decode_action,decode_ack
F=json.loads(Path(__file__).with_name('g4_mapping_fixture.json').read_text())

def request_rotation():
    original=F['independent_basis'];capture=original['capture'];head=quaternion_matrix(original['new_x']['head']['orientation'])
    forward=-head[:,2].copy();forward[1]=0;forward/=np.linalg.norm(forward);up=np.array([0.,1.,0.]);heading=np.column_stack((np.cross(forward,up),up,-forward))
    base=np.array(capture['base_world']).reshape(4,4)[:3,:3];left=np.array(capture['left_world']).reshape(4,4)[:3,:3];up=base[:,2].copy();up/=np.linalg.norm(up);forward=left[:,2].copy();forward-=up*np.dot(forward,up);forward/=np.linalg.norm(forward);right=np.cross(forward,up);right/=np.linalg.norm(right)
    return base.T@np.column_stack((right,-up,forward))@np.diag([1.,-1.,-1.])@heading.T

def replay_state(corrected=True,cls=reader.BrowserState):
    f=copy.deepcopy(F);failure=f['failure'];wire=decode_intent(bytes.fromhex(failure['event']['owner']['raw_hex']));binding=failure['binding']
    actions=reader.ActionEvidence(decode_action,decode_ack)
    for e in f['grab_receipts']:actions.consume(e)
    states={k:v['value']for k,v in f['state_actions'].items()}
    parent=NS(owner_robot_id=wire.robot_id,owner_participant_id=wire.participant_id,owner_state_history={k:[v]for k,v in states.items()},owner_state_actions=states,course={'periodic_source':{'arm_frame_policy':'original_capture_torso_coherent_v1'}},window=lambda i:NS(add_goal=lambda *a,**kw:None))
    b=cls(parent,actions);b.start_ns=2_252_000_000;b.translation_gain=f['gain'];b.attachment=np.array(f['attachment']);b.input_ring[wire.source_time_ns]=failure['sample'];initial=f['stimulus_initial'];b.input_ring[int(initial['source_ns'])]=initial
    b.capture_ring[(wire.frame_epoch,wire.frame_id,wire.profile_hash)]=dict(capture=f['capture']['capture'],received_ns=int(f['capture']['received_ns']));d=f['draw'];b.draw_ring[(wire.frame_epoch,wire.frame_id,wire.profile_hash)]=(int(d['finished_ns']),int(d['finished_ns']))
    if corrected:
        binding['rotation_bx']=request_rotation().tolist();action=actions.accepted[binding['action_id']]['action'];binding['request_basis']=dict(action_id=action.action_id,source_ns=str(action.source_time_ns),rotation_bx=copy.deepcopy(binding['rotation_bx']))
    b.grant_bindings[wire.channel]=[binding]
    return b,failure['event']['owner'],wire,ClockProof(**f['proof']['row']['proof'])

def old_reader():
    namespace={'reader':reader};exec('class OldBrowser(reader.BrowserState):\n'+F['old_match_intent'],reader.__dict__,namespace);return namespace['OldBrowser']

def test_exact_old_source_and_original_failure_before_repair():
    b,row,wire,proof=replay_state(False,old_reader())
    assert pickle.loads(base64.b64decode(F['failure_owner_original_b64']))==row
    assert F['failure_serial']==9905000 and wire.sequence==290901 and wire.source_time_ns==4935386300000
    with pytest.raises(ValueError,match='^admitted_intent_exact_controller_mapping$'):b.match_intent(row,wire,proof)

def test_old_false_stimulus_mapping_equality_rejects_actual_request_basis():
    b,row,wire,proof=replay_state(True,old_reader())
    with pytest.raises(ValueError,match='^original_stimulus_basis_input_binding$'):b.match_intent(row,wire,proof)

def test_full_original_match_path_preserves_identity_time_and_two_distinct_bases():
    b,row,wire,proof=replay_state();assert b.match_intent(row,wire,proof)['source_ns']==wire.source_time_ns
    assert b.grant_bindings['left'][0]['rotation_bx']!=b.grant_bindings['left'][0]['stimulus_basis']['rotation_bx']
    assert b.used_frames==1 and b.stimulus_bases_checked=={b.grant_bindings['left'][0]['action_id']}

def test_stale_metadata_still_fails_the_unmodified_mapping_tolerance():
    b,row,wire,proof=replay_state(False)
    binding=b.grant_bindings['left'][0];action=b.actions.accepted[binding['action_id']]['action'];binding['request_basis']=dict(action_id=action.action_id,source_ns=str(action.source_time_ns),rotation_bx=copy.deepcopy(binding['rotation_bx']))
    with pytest.raises(ValueError,match='^admitted_intent_exact_controller_mapping$'):b.match_intent(row,wire,proof)

def test_independent_original_recenter_geometry_matches_all105_admitted_wires():
    r=request_rotation();pe=[];re=[]
    for case in F['nearby_cases']:
        binding=case['binding'];wire=case['wire'];controller=case['sample']['controllers'][wire['channel']]['pose'];c=quaternion_matrix(controller['orientation']);c0=quaternion_matrix(binding['controller_anchor']['orientation']);a=quaternion_matrix(binding['anchor']['orientation']);attachment=np.array(F['attachment'])
        position=np.array(binding['anchor']['position'])+F['gain']*r@(np.array(controller['position'])+c@attachment-np.array(binding['controller_anchor']['position'])-c0@attachment)
        rotation=r@c@c0.T@r.T@a;pe.append(np.linalg.norm(position-np.array(wire['position'])));re.append(np.max(abs(rotation-quaternion_matrix(wire['orientation']))))
    assert len(pe)==105 and max(pe)<1e-12 and max(re)<1e-12

@pytest.mark.parametrize('damage',['action','source','rotation','missing_rotation','not_dict','missing'])
def test_request_basis_identity_and_source_corruption_rejected(damage):
    b,row,wire,proof=replay_state();request=b.grant_bindings['left'][0]['request_basis']
    if damage=='action':request['action_id']='other'
    elif damage=='source':request['source_ns']=str(int(request['source_ns'])+1)
    elif damage=='rotation':request['rotation_bx'][0][0]+=.001
    elif damage=='missing_rotation':del request['rotation_bx']
    elif damage=='not_dict':b.grant_bindings['left'][0]['request_basis']=[]
    else:del b.grant_bindings['left'][0]['request_basis']
    with pytest.raises(ValueError,match='^original_grab_request_basis_binding$'):b.match_intent(row,wire,proof)

@pytest.mark.parametrize('damage',['position','orientation','robot','participant','source','stamp','state_witness','capture','draw','stimulus_anchor','stimulus_goal'])
def test_original_numeric_identity_state_capture_and_stimulus_checks_remain_strict(damage):
    b,row,wire,proof=replay_state()
    if damage=='position':wire=dataclasses.replace(wire,position=(wire.position[0]+1.0001e-8,*wire.position[1:]))
    elif damage=='orientation':q=list(wire.orientation);q[0]+=1e-7;norm=math.sqrt(sum(x*x for x in q));wire=dataclasses.replace(wire,orientation=tuple(x/norm for x in q))
    elif damage in ('robot','participant'):wire=dataclasses.replace(wire,**{damage+'_id':'forged'})
    elif damage=='source':wire=dataclasses.replace(wire,source_time_ns=wire.source_time_ns+1)
    elif damage=='stamp':b.input_ring[wire.source_time_ns]['state']['stamp']['calibration_revision']+=1
    elif damage=='state_witness':row['state_witness_adopted']=False
    elif damage=='capture':b.capture_ring.clear()
    elif damage=='draw':b.draw_ring.clear()
    elif damage=='stimulus_anchor':b.grant_bindings['left'][0]['stimulus_basis']['controller_anchor']['position'][0]+=.001
    else:b.grant_bindings['left'][0]['stimulus_basis']['source_goal']['position'][0]+=.001
    with pytest.raises(ValueError):b.match_intent(row,wire,proof)
