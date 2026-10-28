"""Original selection rejection replay; no owner/browser or fresh-run verdict."""
import base64, copy, json, os, sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest

CANDIDATE=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE', '/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/neck-follow/candidate'))
sys.path.insert(0,str(CANDIDATE/'tools'))
from measured_selection import DirectMeasuredSelection
from teleop_v2.actions import decode_action
from teleop_v2.body_physics_record import dtype_for
from teleop_v2.domain import FrameReference

FIXTURE=json.loads(Path(__file__).with_name('g4_reacquisition_fixture.json').read_text())

def selector_case(case, *, captured_current=False):
    row=np.frombuffer(base64.b64decode(case['raw_physics_b64']),dtype=dtype_for(30,29,23),count=1)[0]
    wrists={s:(row['wrists_world'][i,:3].copy(),row['wrists_world'][i,3:].reshape(3,3).copy()) for i,s in enumerate(('left','right'))}
    base_position=row['base_world'][:3];base_rotation=row['base_world'][3:].reshape(3,3)
    current=SimpleNamespace(sample_ns=int(row['times'][0]),wrists=wrists,
        wrist_in_base=lambda side:(base_rotation.T@(wrists[side][0]-base_position),base_rotation.T@wrists[side][1]))
    data=copy.deepcopy(case['capture']);ref=FrameReference(**data['reference'])
    if captured_current:data['wrists_world']=[[s,p.tolist(),r.reshape(-1).tolist()] for s,(p,r) in wrists.items()]
    capture=SimpleNamespace(model_hash=data['model_hash'],reference=ref,wrists_world=data['wrists_world'])
    runtime=SimpleNamespace(registry=SimpleNamespace(capture=lambda _ref:capture),model=SimpleNamespace(identity=capture.model_hash),
        last_observation=current,observation_sequence=1)
    selector=DirectMeasuredSelection(runtime,ref.profile_hash)
    action=decode_action(bytes.fromhex(case['owner_row']['raw_hex']))
    return selector,action,SimpleNamespace(reference=ref),SimpleNamespace(sequence=1),case['owner_row']['received_ns'],capture

@pytest.mark.parametrize('case',FIXTURE['cases'],ids=lambda c:c['action']['action_id'])
def test_original_capture_current_geometry_reproduces_exact_owner_selection_result(case):
    selector,action,frame,observation,now,_=selector_case(case)
    evidence=selector(action.channel,action.selection,frame,observation,now)
    assert (evidence is not None) is case['owner_row']['ack']['accepted']
    detail=selector.last[action.channel]
    assert detail['point_distance_m']==pytest.approx(case['point_distance_m'],abs=1e-12)
    assert detail['measured_capture_drift_m']==pytest.approx(case['capture_drift_m'],abs=1e-12)
    assert detail['translation_bound_m']==.005
    assert detail['rotation_bound_rad']==pytest.approx(np.radians(2))
    if not case['owner_row']['ack']['accepted']:
        assert detail['point_distance_m']<=.06
        assert detail['measured_capture_drift_m']>.005

def test_settled_geometry_passes_but_radius_drift_rotation_and_freshness_remain_binding():
    failed=next(c for c in FIXTURE['cases'] if not c['owner_row']['ack']['accepted'])
    selector,action,frame,observation,now,capture=selector_case(failed,captured_current=True)
    assert selector(action.channel,action.selection,frame,observation,now) is not None
    # Counterfactual geometry isolates the unchanged gates; it supplies no live qualification.
    for mode in ('drift','rotation','radius','stale'):
        selector,action,frame,observation,now,capture=selector_case(failed,captured_current=True)
        side=('left','right').index(action.channel)
        if mode=='drift':capture.wrists_world[side][1][0]+=.0050001
        if mode=='rotation':
            angle=np.radians(2.001);r=np.array([[np.cos(angle),-np.sin(angle),0],[np.sin(angle),np.cos(angle),0],[0,0,1]])
            capture.wrists_world[side][2]=(np.asarray(capture.wrists_world[side][2]).reshape(3,3)@r).reshape(-1).tolist()
        if mode=='radius':capture.wrists_world[side][1][:]=[10,10,10]
        if mode=='stale':now=selector.runtime.last_observation.sample_ns+250_000_001
        assert selector(action.channel,action.selection,frame,observation,now) is None
