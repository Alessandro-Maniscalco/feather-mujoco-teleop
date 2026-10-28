"""Pure saved-original startup/lifecycle regression; no model or owner."""
from pathlib import Path
from types import SimpleNamespace as NS
import copy,importlib.util,json,os
import pytest
import read_g4_campaign as r
from test_g4_torso import browser,FIXTURE as OLD
from teleop_v2.actions import decode_action,decode_ack
from teleop_v2.transport import ClockProof
F=json.loads(Path(__file__).with_name('g4_startup_fixture.json').read_text())

def saved_browser(module=r):
    course=json.loads((Path(F['source']).parents[1]/'g4-course.json').read_text())
    p=NS(course=course,verify_capture=lambda c:None,advance_owner=lambda t:None,owner_source_max=None,_finalize_windows=lambda t:None)
    return module.BrowserState(p,module.ActionEvidence(decode_action,decode_ack))

def test_saved_actual_rows_process_in_order_keep_failed_history_and_earliest_originals():
    b=saved_browser()
    for row in F['rows']:b.process_row(copy.deepcopy(row))
    assert b.checks['browser_history_no_loss'] is False # Original errors are not erased/regraded.
    assert b.input_rows==sum(len(x['samples'])for x in F['rows'])
    allcaps=[c for row in F['rows']for c in row['captures']]
    for key,entry in b.capture_ring.items():
        assert entry['received_ns']==min(int(c['received_ns'])for c in allcaps if r.frame_key(c['capture']['reference'])==key)
    assert len(allcaps)==58 and len(b.capture_ring)<len(allcaps)

def test_saved_preimage_reproduces_actual_integration_failure():
    path=Path(os.environ.get('TELEOP_G4_STARTUP_PREIMAGES',str(Path(__file__).resolve().parents[1]/'qualification/evidence/rolling-evidence-20261026/before-torso-startup-v11/minimal')))/'read_g4_campaign.py'
    spec=importlib.util.spec_from_file_location('old_startup_reader',path);old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
    b=saved_browser(old)
    # Saved old inputs stop before the failed epoch tick, but permit reproducing
    # the absent per-input metadata case on the first observed new capture.
    for row in F['rows']:b.process_row(copy.deepcopy(row))
    latest=next(c['capture']for c in F['rows'][-1]['captures']if c['capture']['reference']['frame_id']==65)
    previous=copy.deepcopy(F['rows'][-1]['samples'][-1]);previous['torso']['reference']=latest['reference'];previous['torso']['source_ns']=latest['source']['original_ns']
    with pytest.raises(ValueError,match='original_torso_identity_stable'):
        b.observe_torso(previous,int(previous['source_ns'])+100_000_000)

@pytest.mark.parametrize('mode',['premotion','terminal','stopped','terminal_no_stop','motion','late_premotion','early_terminal','static','regress','stale','future','missing'])
def test_reader_lifecycle_epoch_and_timing_fences(mode):
    b=browser();c=copy.deepcopy(OLD['rows'][0]['capture'])
    import g4_torso as torso
    h=torso.measured_torso(c);stamp=int(c['source']['original_ns']);source=12_000_000_000
    def sample(cap,ns):
        b.capture_ring[r.frame_key(cap['reference'])]=dict(capture=cap,received_ns=ns-1)
        return dict(source_ns=ns,arm_phase_ns=1_000_000_000,phase='enable',b=False,controllers={s:dict(grip=False)for s in ('left','right')},torso=dict(reference=cap['reference'],source_ns=cap['source']['original_ns'],height_m=h,baseline_m=h),arm_goals={s:dict(position=torso.goal_position(b.parent.course['motif']['samples'],s,1.).tolist(),orientation=[0,0,0,1])for s in ('left','right')})
    b.latest_proof=(NS(bounds=lambda *a:(source-100_000_000,source-99_000_000)),source)
    b.start_ns=source+1_000_000_000
    first=sample(c,source);b.observe_torso(first,source)
    c2=copy.deepcopy(c);c2['reference']['epoch']='new';c2['reference']['frame_id']+=1;c2['source']['original_ns']=str(stamp+1)
    second=sample(c2,source+1)
    if mode=='terminal':b.end_ns=source;second.update(phase='end_stop',b=True)
    elif mode=='stopped':b.end_ns=source;second.update(phase='stopped',state=dict(stopped=True))
    elif mode=='terminal_no_stop':b.end_ns=source;second.update(phase='end_stop',b=False)
    elif mode=='motion':b.start_ns=source-1;second['phase']='course'
    elif mode=='late_premotion':b.start_ns=source-1
    elif mode=='early_terminal':b.end_ns=source+2;second.update(phase='end_stop',b=True)
    elif mode=='static':c2['model_hash']='wrong'
    elif mode=='regress':c2['source']['original_ns']=str(stamp-1);second['torso']['source_ns']=str(stamp-1)
    elif mode=='stale':b.latest_proof=(NS(bounds=lambda *a:(source-500_000_001,source-1)),source)
    elif mode=='future':b.latest_proof=(NS(bounds=lambda *a:(source,source+2)),source)
    elif mode=='missing':second.pop('torso')
    if mode in ('premotion','terminal','stopped'):
        # Change the measured lift without changing the geometric baseline.
        import numpy as np
        base=np.asarray(c2['base_world']).reshape(4,4)
        for eye in ('left_world','right_world'):
            matrix=np.asarray(c2[eye]).reshape(4,4);matrix[:3,3]+=.001*base[:3,2];c2[eye]=matrix.reshape(-1).tolist()
        second['torso']['height_m']=torso.measured_torso(c2)
        for side in ('left','right'):second['arm_goals'][side]['position'][2]+=.001
        b.observe_torso(second,source+1);assert b.torso_origin==h
    else:
        with pytest.raises(ValueError):b.observe_torso(second,source+1)

@pytest.mark.parametrize('change',['same','earlier','later','source','geometry','type'])
def test_duplicate_capture_equality_and_earliest_original_received(change):
    b=saved_browser();row=copy.deepcopy(F['rows'][0]['captures'][0]);b._capture(row);again=copy.deepcopy(row);t=int(row['received_ns'])
    if change=='earlier':again['received_ns']=str(t-1)
    elif change=='later':again['received_ns']=str(t+1)
    elif change=='source':again['capture']['source']['original_ns']=str(int(again['capture']['source']['original_ns'])+1)
    elif change=='geometry':again['capture']['base_world'][3]+=.001
    elif change=='type':again['capture']['reference']['frame_id']=float(again['capture']['reference']['frame_id'])
    if change in ('source','geometry','type'):
        with pytest.raises(ValueError,match='duplicate_payload'):b._capture(again)
    else:
        b._capture(again);assert b.capture_ring[r.frame_key(row['capture']['reference'])]['received_ns']==min(t,int(again['received_ns']))
