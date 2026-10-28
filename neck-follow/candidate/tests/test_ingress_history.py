"""Authentic receipt history affects fitting only, never newest authority."""
from dataclasses import replace
import pickle

import numpy as np
import pytest

from test_domain import Rig,START
from teleop_v2.transport import WireIntent,ParsedIntent,ClockProof,encode_intent,to_domain_intent
from teleop_v2.ingress_history import NativePoseWindow,qualified_history,POLICY
from teleop_v2.source_history import SourceHistory
from teleop_v2.history_codec import encode_history,estimate_packed


def setup(times=(0,16_680_000,33_360_000,50_047_719)):
    r=Rig();r.acquire();stamp=r.s.stamp('left');window=NativePoseWindow()
    parsed=[]
    for sequence,t in enumerate(times):
        wire=WireIntent('sim',stamp.session_epoch,'operator','left',stamp.grab_generation,stamp.stop_generation,
            sequence,START+1_000_000+t,'xr','config','model',stamp.scene_revision,stamp.calibration_revision,
            (.4-.004*t/1e9,-.2,.8),(0.,0.,0.,1.),r.ref.epoch,r.ref.frame_id,r.ref.profile_hash,
            START,START+1_000_000_000)
        parsed.append(ParsedIntent(encode_intent(wire)))
        window.observe(parsed[-1],'operator')
    r.refresh(START+max(times)+2_000_000)
    proof=ClockProof('xr',0,0,START,START+1_000_000_000,0)
    newest=to_domain_intent(parsed[-1].wire,proof,r.now,expected_robot_id='sim',authenticated_participant='operator')
    assert r.s.submit_intent(newest,r.now)
    event={'participant_id':'operator','data':parsed[-1].raw,'parsed_intent':parsed[-1],
        'original_pose_history':tuple(window.rows),'pose_history_policy':dict(POLICY)}
    return r,proof,newest,event,parsed


def test_reproduced_50_047_719ns_gap_resets_old_fit_but_original_received_inputs_recover_rate():
    r,proof,newest,event,parsed=setup()
    old=SourceHistory()
    first=to_domain_intent(parsed[0].wire,proof,r.now,expected_robot_id='sim',authenticated_participant='operator')
    old.observe(first,r.now);assert old.observe(newest,r.now)=='history_gap_reset'
    assert estimate_packed(encode_history(old.snapshot()),newest,r.now).linear==(0.,0.,0.)
    before=(r.s.channels['left'].latest,r.s.channels['left'].last_sequence,r.s.channels['left'].mode,len(r.s.events))
    history=qualified_history(event,newest,proof,r.now,r.s)
    rate=estimate_packed(encode_history(history.snapshot()),newest,r.now)
    assert rate.admitted and rate.samples==4
    np.testing.assert_allclose(rate.linear,(-.004,0,0),atol=1e-14,rtol=0)
    assert [i.source.original for i,_ in history.snapshot()]==[p.wire.source_time_ns for p in parsed]
    assert all(admitted==r.now for _,admitted in history.snapshot())
    assert rate.expiry_ns==newest.source.earliest_ns+200_000_000
    assert before==(r.s.channels['left'].latest,r.s.channels['left'].last_sequence,r.s.channels['left'].mode,len(r.s.events))
    # Owner scheduling's ordinary duplicate observation does not erase history.
    assert history.observe(newest,r.now+1)=='duplicate' and len(history.snapshot())==4


@pytest.mark.parametrize('field,value',[('session_epoch','other'),('grab_generation',99),('stop_generation',99),
    ('config_hash','other'),('model_hash','other'),('scene_revision',99),('calibration_revision',99),
    ('clock_epoch','other'),('frame_epoch','other'),('profile_hash','other'),('channel','right')])
def test_native_window_resets_all_identity_and_geometry_epochs(field,value):
    _,_,_,_,parsed=setup();window=NativePoseWindow()
    window.observe(parsed[0],'operator')
    changed=ParsedIntent(encode_intent(replace(parsed[1].wire,**{field:value})))
    assert window.observe(changed,'operator')==(changed,)


def test_native_window_bounds_original_span_size_and_duplicate_replay():
    _,_,_,event,parsed=setup(tuple(n*10_000_000 for n in range(20)))
    assert len(event['original_pose_history'])==8
    window=NativePoseWindow();window.observe(parsed[-2],'operator')
    assert window.observe(parsed[-2],'operator')==(parsed[-2],)
    assert window.observe(parsed[0],'operator')==()
    assert window.observe(parsed[-1],'operator')==(parsed[-1],)
    with pytest.raises(ValueError):window.observe(parsed[0],'attacker')
    assert len(pickle.dumps(event))<POLICY['received_pose_slot_bytes']
    _,_,_,event,_=setup((0,100_000_001))
    assert len(event['original_pose_history'])==1


@pytest.mark.parametrize('fault',['sender','raw','policy','list','empty','overflow','reorder','duplicate',
    'mixed_generation','frame','oldest_expired','proof','future','not_admitted','released','stopped','span'])
def test_history_rejects_malformed_or_stale_context_without_mutating_authority(fault):
    r,proof,newest,event,parsed=setup();rows=list(event['original_pose_history'])
    if fault=='sender':event['participant_id']='attacker'
    elif fault=='raw':event['data']=parsed[0].raw
    elif fault=='policy':event['pose_history_policy']={}
    elif fault=='list':event['original_pose_history']=rows
    elif fault=='empty':event['original_pose_history']=()
    elif fault=='overflow':event['original_pose_history']=tuple(rows*3)
    elif fault=='reorder':event['original_pose_history']=(rows[1],rows[0],rows[-1])
    elif fault=='duplicate':event['original_pose_history']=(rows[0],rows[0],rows[-1])
    elif fault in ('mixed_generation','frame','future','span'):
        changes={'mixed_generation':{'stop_generation':99},'frame':{'frame_id':999},
                 'future':{'source_time_ns':r.now+1},'span':{'source_time_ns':START-60_000_000}}[fault]
        rows[0]=ParsedIntent(encode_intent(replace(rows[0].wire,**changes)))
        event['original_pose_history']=tuple(rows)
    elif fault=='oldest_expired':r.refresh(START+201_000_000)
    elif fault=='proof':proof=replace(proof,expires_ns=r.now-1)
    elif fault=='not_admitted':r.s.channels['left'].latest=replace(newest,sequence=99)
    elif fault=='released':r.s.grip('left',False,'operator',r.s.session_epoch,r.now)
    elif fault=='stopped':r.s.stop('stop','operator',r.s.session_epoch,r.now)
    before=(r.s.channels['left'].latest,r.s.channels['left'].last_sequence,r.s.channels['left'].mode,len(r.s.events))
    assert qualified_history(event,newest,proof,r.now,r.s) is None
    assert before==(r.s.channels['left'].latest,r.s.channels['left'].last_sequence,r.s.channels['left'].mode,len(r.s.events))


def test_pre_brake_history_cannot_restart_an_old_rate():
    r,proof,newest,event,_=setup()
    r.s._brake('left','unannounced',newest.source.earliest_ns-1,invalidate=False)
    result=qualified_history(event,newest,proof,r.now,r.s)
    assert len(result.snapshot())==1
    assert estimate_packed(encode_history(result.snapshot()),newest,r.now).linear==(0.,0.,0.)
