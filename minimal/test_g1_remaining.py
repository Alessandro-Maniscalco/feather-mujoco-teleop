"""Original-bound corruption controls, never qualification from fixtures."""
import sys,copy,json
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from g1_remaining import batch_component,lease_evidence,lag_component
from teleop_v2.transport import ClockProof
from g1_native_retirement import exact_retirement,counter_checks,registered_retirement
from g1_pixels import metrics,safe_leaf

def test_batch_original_binding_and_no_physics_during_ingress():
 actions=[dict(kind='action',received_ns=20),dict(kind='ingress_batch',started_ns=10,finished_ns=30,actions=1)]
 assert batch_component(actions,[dict(original_ns=1),dict(original_ns=40)])['verdict'].startswith('Pass')
 assert not batch_component(actions,[dict(original_ns=1),dict(original_ns=25)])['checks']['all_actions_bound_to_one_complete_batch']
 bad=copy.deepcopy(actions);bad[0]['received_ns']=31
 assert not batch_component(bad,[])['checks']['all_actions_bound_to_one_complete_batch']

def test_missing_batch_terminal_cannot_pass():
 assert not batch_component([dict(kind='action',received_ns=20)],[dict(original_ns=1)])['checks']['all_actions_bound_to_one_complete_batch']

def state_fixture():
 proof=ClockProof('clock',0,0,0,1_000_000_000,0);source=proof.map(100_000_000,100_000_000);stamp=dict(session_epoch='s',stop_generation=0,config_hash='c',model_hash='m',scene_revision=0,calibration_revision=1,grab_generation=3)
 lease=dict(pressed=True,edge=(2,10),source=source,stamp=stamp)
 return proof,source,stamp,lease

def test_raw_state_edge_replay_or_false_or_context_cannot_renew():
 p,source,stamp,lease=state_fixture()
 assert lease_evidence(lease,2,stamp,{},[3,3],'focus:global',source,150_000_000)
 assert not lease_evidence(lease,3,stamp,{},[3,3],'focus:global',source,150_000_000)
 bad=dict(lease,pressed=False);assert not lease_evidence(bad,2,stamp,{},[3,3],'focus:global',source,150_000_000)
 assert not lease_evidence(lease,2,dict(stamp,stop_generation=1),{},[3,3],'focus:global',source,150_000_000)

def test_original_overlapping_handoff_cannot_bridge_expired_gap():
 p,source,stamp,lease=state_fixture();new=p.map(290_000_000,290_000_000)
 assert lease_evidence(lease,2,stamp,{},[3,3],'focus:global',new,310_000_000)
 new=p.map(310_000_000,310_000_000)
 assert not lease_evidence(lease,2,stamp,{},[3,3],'focus:global',new,310_000_000)

def test_wrong_grab_cannot_use_prior_TRUE_witness():
 p,source,stamp,lease=state_fixture();new=p.map(400_000_000,400_000_000);prior={'left':dict(stamp=stamp,source=p.map(350_000_000,350_000_000),edges={'grip:left':lease['edge']})}
 assert lease_evidence(lease,2,stamp,prior,[3,3],'grip:left',new,400_000_000)
 assert not lease_evidence(lease,2,stamp,prior,[4,3],'grip:left',new,400_000_000)

def test_retirement_requires_exact_old_timestamp_and_registered_successor():
 old=dict(frame_id=1,capture_ns=100,epoch='old',native_submitted_ns=110,retired_receipt=True,active_capture_epoch='new');new=dict(frame_id=2,capture_ns=200,epoch='new',native_submitted_ns=210)
 rejected=dict(metadata_present=True,frame_id=1,original_time_size=8,original_time_hex=f'{100:016x}',observed_ns=220)
 assert exact_retirement(rejected,[old,new],['old','new'])
 assert exact_retirement(dict(rejected,original_time_hex=f'{101:016x}'),[old,new],['old','new']) is None
 assert exact_retirement(rejected,[old,new],['new','old']) is None

def test_registered_retirement_cannot_invent_or_reorder_originals():
 capture=dict(frame_id=1,capture_ns=100,epoch='old',native_submitted_ns=110)
 event=dict(retired_capture_epoch='old',active_capture_epoch='new',observed_ns=200,registered_originals=((1,100,110),))
 assert registered_retirement([capture],event,['old','new'])[0]['retired_receipt']
 with pytest.raises(ValueError):registered_retirement([capture],dict(event,registered_originals=((1,101,110),)),['old','new'])

def test_native_rejection_and_drop_counters_remain_strict():
 counts=dict(raw_decoder_events=11,eligible_decoder_events=10,unique_eligible_decoder_frames=10,rgb_dropped=0)
 checks=counter_checks(counts,{'decoded_without_capture_identity':1},[{}],0,[None],0)
 assert not checks['every_rejected_decode_has_exact_retirement']
 counts['rgb_dropped']=1;assert not counter_checks(counts,{},[],0,[],0)['no_actual_native_handoff_drops']

def test_pixel_metrics_reject_swap_or_detail_loss():
 yy,xx=np.indices((64,64));a=np.repeat((((xx//4+yy//4)%2)*255)[:,:,None],3,axis=2).astype(np.uint8)
 assert metrics(a,a)['psnr_db']>100
 assert metrics(a,255-a)['psnr_db']<10
 assert metrics(a,np.full_like(a,127))['gradient_nrmse']>.9

def test_pixel_leaf_cannot_escape_or_use_symlink(tmp_path):
 (tmp_path/'a').write_text('x');(tmp_path/'b').symlink_to(tmp_path/'a')
 with pytest.raises(ValueError):safe_leaf(tmp_path,'../a')
 with pytest.raises(ValueError):safe_leaf(tmp_path,'b')


def test_changed_body_lag_is_scoped_to_its_own_axis_without_renewing_expiry():
 from dataclasses import asdict
 p,source,stamp,lease=state_fixture()
 def action(at,left,right):
  wire=dict(stamp,action_type='body',clock_epoch='clock',source_time_ns=at,payload=dict(controls=dict(left_stick=left,right_stick=right,l3=False,r3=False)))
  return dict(kind='action',received_ns=at,ack=dict(accepted=True),raw_hex=json.dumps(wire).encode().hex())
 actions=[dict(kind='clock_proof',proof=asdict(p)),action(100_000_000,[0,-.65],[0,0]),action(150_000_000,[0,-.65],[0,-.7])]
 samples=[dict(original_ns=162_000_000,physics_revision=1,operation=dict(phase='enabled'),authority=[dict(group='steering',mode='pursuit',source=asdict(source),deadline_ns=300_000_000,reference_revision=1)])]
 boundary=[[0,158_000_000,160_000_000,1,162_000_000]]
 assert lag_component(actions,samples,boundary)['checks']['every_changed_body_source_within40ms']
 actions[-1]=action(150_000_000,[.5,-.65],[0,-.7])
 assert not lag_component(actions,samples,boundary)['checks']['every_changed_body_source_within40ms']


@pytest.mark.parametrize('error',[ValueError('corrupt_pixels'),FileNotFoundError('missing_originals')])
def test_pixel_cli_failure_preserves_incomplete_report(tmp_path,monkeypatch,error):
 import g1_pixels
 def fail(*args):raise error
 monkeypatch.setattr(g1_pixels,'read_pixels',fail);out=tmp_path/'report.json'
 monkeypatch.setattr(sys,'argv',['g1_pixels.py','--runtime',str(tmp_path),'--native-pixels',str(tmp_path),'--operator-pixels',str(tmp_path),'--browser',str(tmp_path),'--output',str(out)])
 assert g1_pixels.main()==1
 assert json.loads(out.read_text())['g1_admission'] is False


# The clock reader uses the selected local Node, not the original machine path.
import shutil
import g1_remaining as g1

def _portable_original_exchange():
    e=dict(epoch='clock',generation=1,localSent='100',sourceReceived='110',sourceSent='110',localReceived='120',lifetime='1000000000',driftPpm=0)
    proof=g1.ClockProof.from_exchange(e['epoch'],100,110,110,120,lifetime_ns=1000000000,drift_ppm=0)
    q=dict(lower=str(proof.offset_lower_ns),upper=str(proof.offset_upper_ns),established=str(proof.established_ns),expires=str(proof.expires_ns))
    return [dict(clocks=dict(dropped=0,start=0,exchanges=[e]),clock_proof=q)]

def test_clock_replay_uses_node_on_path(monkeypatch):
    assert shutil.which('node'), 'preflight requires node on PATH'
    monkeypatch.delenv('TELEOP_NODE',raising=False)
    assert all(g1.clock_component(_portable_original_exchange(),g1.CANDIDATE)['checks'].values())

def test_explicit_node_override_does_not_silently_fall_back(monkeypatch):
    monkeypatch.setenv('TELEOP_NODE','/missing/explicit-node')
    with pytest.raises(FileNotFoundError):g1.clock_component(_portable_original_exchange(),g1.CANDIDATE)

def test_missing_node_is_explicit(monkeypatch):
    monkeypatch.delenv('TELEOP_NODE',raising=False);monkeypatch.setenv('PATH','')
    with pytest.raises(FileNotFoundError,match='Node required'):
        g1.clock_component(_portable_original_exchange(),g1.CANDIDATE)
