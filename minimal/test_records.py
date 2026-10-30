"""Meaningful original-state and failure-isolation checks for the step recorder."""
from pathlib import Path
import sys,types
import numpy as np
import pytest
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[1]/'neck-follow/candidate/src')]
from records import StreamMinimalPhysics,MinimalRecords,qualification_manifest
from teleop_v2.body_physics_record import decode,GROUPS
from teleop_v2.motion import JointState

class Recorder:
    def __init__(self):self.streams=[];self.rows=[];self.accept=True
    def stream(self,name,metadata):self.streams.append((name,metadata));return len(self.streams)
    def offer(self,stream,value):self.rows.append((stream,value));return self.accept

def rig():
    ns=types.SimpleNamespace;zero=JointState.create(np.zeros(20));w=JointState.create(np.zeros(3))
    source=ns(clock_epoch='original-xr',original=101,earliest_ns=100,latest_ns=110,proof_expires_ns=999999)
    raw=ns(revision=2,sample_ns=2000,simulation_time_s=.004,actuator_force=np.zeros(23),qpos=np.zeros(30),qvel=np.zeros(29),qacc=np.zeros(29),
        wrists={s:(np.zeros(3),np.eye(3)) for s in ('left','right')},base_position=np.zeros(3),base_rotation=np.eye(3))
    o=ns(original=raw,support_enabled=True,body=zero,wheels=w,body_effort=np.zeros(20),wheel_effort=np.zeros(3))
    axes=tuple((name,'pursuit' if name=='left' else 'hold',200100,100000,source,'epoch',4)for name in GROUPS)
    b=dict(prior_revision=1,prior_sample_ns=1000,fence_ns=1500,body_reference=zero,wheel_reference=w,axes=axes,support_enabled=True,
        operator_enabled=True,stop_latched=False,healthy=True,focused=True,clock_valid=True,connected=True,session_epoch='session',
        generations=(1,2,3,4,5),operation=None,operation_generation=7,operation_phase='enabled',parking=False)
    rt=ns(configuration=ns(motion_policy='rhoda_joint_collision_local_hold_v1',identity='config'),model=ns(identity='model',mj=ns(nq=30,nv=29,nu=23)),
        last_applied_interval=b,stats={'substeps':2},operations=ns(generation=999),supervisor=ns(operator_enabled=False))
    return rt,o,ns(accepted=True),zero,w

def test_original_pre_authority_is_not_post_state_or_retimed():
    rt,o,g,b,w=rig();recorder=Recorder();sink=StreamMinimalPhysics(rt,recorder)
    assert sink.record(o,g,b,w)
    row=decode(recorder.rows[0][1]);boundary=np.frombuffer(recorder.rows[1][1],dtype='<i8')
    assert row['flags']['operator_enabled'] is True and rt.supervisor.operator_enabled is False
    assert row['operation']['generation']==7 and row['context']==(1,2,3,4,5)
    assert row['authority'][0]['source']['original_ns']==101 and row['authority'][0]['source']['earliest_ns']==100
    assert row['authority'][0]['mode']=='pursuit' and row['authority'][0]['budget_ns']==100000
    assert row['authority'][1]['budget_ns'] is None
    assert boundary.tolist()==[1,1000,1500,2,2000] and row['original_ns']==2000

def test_passive_is_explicit_no_pursuit_and_missing_binding_is_visible():
    rt,o,g,b,w=rig();rt.last_applied_interval.update(support_enabled=False,operator_enabled=False,body_reference=None,wheel_reference=None,
        axes=tuple((n,'passive',0,0,None,'epoch',0)for n in GROUPS));o.support_enabled=False
    rec=Recorder();sink=StreamMinimalPhysics(rt,rec);assert sink.record(o,g,b,w)
    row=decode(rec.rows[0][1]);assert all(a['mode']=='hold' and a['source'] is None for a in row['authority'])
    assert not row['flags']['owner_support_enabled']
    rt.last_applied_interval=None;assert not sink.record(o,g,b,w)
    assert sink.receipt()['drops']==1 and not sink.receipt()['complete']

def test_optional_recorder_failure_does_not_change_actuation_or_authority():
    rt,o,g,b,w=rig();rec=Recorder();rec.accept=False;sink=StreamMinimalPhysics(rt,rec);before=rt.last_applied_interval.copy()
    assert not sink.record(o,g,b,w) and sink.receipt()['drops']==1
    assert rt.last_applied_interval==before and rt.supervisor.operator_enabled is False

def test_manifest_pins_current_guard_contract_and_recorder(tmp_path):
    import hashlib
    candidate=Path(__file__).resolve().parents[1]/'neck-follow/candidate'
    course=tmp_path/'course.json';course.write_text('{}\n');rt,*_=rig();rt.configuration.files=()
    asset=tmp_path/'asset';asset.write_bytes(b'asset')
    rt.configuration.files=tuple((str(asset),__import__('hashlib').sha256(asset.read_bytes()).hexdigest()) for _ in range(3))
    rt.model.manifest={'files':{str(asset):__import__('hashlib').sha256(asset.read_bytes()).hexdigest()}}
    manifest=qualification_manifest(rt,candidate,course)
    for path in (Path(__file__).with_name('rhoda_guard.py'),Path(__file__).with_name('records.py'),Path(__file__).with_name('park_readiness.mjs'),candidate/'operator/camera/control-wire.mjs',candidate.parents[1]/'REQUIREMENTS_and_SPECS.md'):
        assert manifest['source_files_sha256'][str(path)]==hashlib.sha256(path.read_bytes()).hexdigest()
    assert manifest['course_sha256']==hashlib.sha256(course.read_bytes()).hexdigest()

def test_rhoda_recording_does_not_require_legacy_numerical_guard(tmp_path,monkeypatch):
    import teleop_v2.body_numeric_guard as legacy
    def unavailable():raise AssertionError('removed guard must not be constructed or required')
    monkeypatch.setattr(legacy,'artifact_paths',unavailable)
    candidate=Path(__file__).resolve().parents[1]/'neck-follow/candidate'
    course=tmp_path/'course.json';course.write_text('{}\n');rt,*_=rig()
    rt.configuration.motion_policy='rhoda_joint_collision_local_hold_v1';rt.configuration.files=()
    asset=tmp_path/'asset';asset.write_bytes(b'asset')
    rt.configuration.files=tuple((str(asset),__import__('hashlib').sha256(asset.read_bytes()).hexdigest()) for _ in range(3))
    rt.model.manifest={'files':{str(asset):__import__('hashlib').sha256(asset.read_bytes()).hexdigest()}}
    manifest=qualification_manifest(rt,candidate,course)
    names={Path(p).name for p in manifest['source_files_sha256']}
    assert 'rhoda_guard.py' in names and 'numerical_reserve.py' not in names

def test_advisory_fault_queue_uses_original_identity_and_cannot_rearm():
    rt,o,g,b,w=rig();rt.events=[];rt.collision_sample=None;rt.status_label='Fault';rt.operations.phase='supported_hold'
    rt.supervisor.session_epoch='session';rt.last_observation=o.original;rt.faults=[dict(reason='measured_limits',now_ns=1234,physics_revision=1,sample_ns=1200,simulation_s=.002,details={'credential':'hide'})]
    class Trace:
        def __init__(self,*_):self.faults=[]
        def record(self,event):return True
        def fault(self,reason,event,**identity):self.faults.append((reason,event,identity));return True
        def close(self):return {'stream_drops':0,'incidents':{'capture_complete':True}}
    record=MinimalRecords(rt,Recorder(),Path('/unused'),trace_factory=Trace)
    record.cycle({'owner_completed_ns':3000,'final_revision':2})
    reason,event,identity=record.trace.faults[0]
    assert reason=='measured_limits' and event['original_ns']==1234 and identity=={'epoch':'session','material_identity':'config'}
    assert event['physics_revision']==1 and event['sample_ns']==1200 and event['simulation_s']==.002
    assert event['queued_observation_revision']==2 and event['queued_observation_sample_ns']==2000
    assert rt.supervisor.operator_enabled is False and record.close()['complete']


def test_live_swerve_policy_records_exact_identity_and_unknown_policy_is_rejected():
    import pytest
    rt,o,g,b,w=rig();rt.configuration.motion_policy='rhoda_joint_collision_live_swerve_v1'
    rec=Recorder();sink=StreamMinimalPhysics(rt,rec)
    assert sink.record(o,g,b,w)
    assert sink.runtime.configuration.motion_policy=='rhoda_joint_collision_live_swerve_v1'
    rt.configuration.motion_policy='unknown-future-policy'
    with pytest.raises(ValueError,match='explicit_minimal_record_owner_required'):
        StreamMinimalPhysics(rt,Recorder())


def test_release_manifest_rechecks_real_configuration_and_asset_bytes(tmp_path):
    import hashlib
    candidate=Path(__file__).resolve().parents[1]/'neck-follow/candidate'
    course=tmp_path/'course.json';course.write_text('{}\n')
    config=tmp_path/'profile.json';config.write_bytes(b'profile')
    asset=tmp_path/'asset';asset.write_bytes(b'asset')
    digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    rt,*_=rig();rt.configuration.files=tuple((str(config),digest(config)) for _ in range(3))
    rt.model.manifest={'files':{str(asset):digest(asset)}}
    manifest=qualification_manifest(rt,candidate,course)
    root=candidate.parents[1]
    assert manifest['schema']=='minimal-qualification-inputs-v2'
    for path in (config,asset,root/'docs/DECISIONS_INDEX.md',root/'qualification-decisions.json'):
        assert manifest['source_files_sha256'][str(path)]==digest(path)
    import json
    historical=json.loads((root/'qualification-decisions.json').read_text())['files']
    assert all(str(root/name) not in manifest['source_files_sha256'] for name in historical)
    assert 'archived-decision-contents-not-included' in manifest['contract_binding']
    asset.write_bytes(b'drift')
    with pytest.raises(ValueError,match='qualification_input_changed'):
        qualification_manifest(rt,candidate,course)
    asset.unlink()
    with pytest.raises(FileNotFoundError):
        qualification_manifest(rt,candidate,course)
    asset.write_bytes(b'asset');config.write_bytes(b'drift')
    with pytest.raises(ValueError,match='qualification_input_changed'):
        qualification_manifest(rt,candidate,course)
    config.unlink()
    with pytest.raises(FileNotFoundError):
        qualification_manifest(rt,candidate,course)


def test_release_manifest_rejects_absent_input_catalogs(tmp_path):
    candidate=Path(__file__).resolve().parents[1]/'neck-follow/candidate'
    course=tmp_path/'course.json';course.write_text('{}\n')
    rt,*_=rig();rt.configuration.files=();rt.model.manifest={'files':{}}
    with pytest.raises(ValueError,match='qualification_inputs_missing'):
        qualification_manifest(rt,candidate,course)


def test_release_manifest_rejects_profile_changed_after_candidate_scan(tmp_path,monkeypatch):
    import hashlib
    import teleop_v2.evidence as evidence
    candidate=tmp_path/'candidate';candidate.mkdir()
    profile=candidate/'profile.json';profile.write_bytes(b'actual-profile')
    expected=hashlib.sha256(profile.read_bytes()).hexdigest()
    asset=tmp_path/'asset';asset.write_bytes(b'model')
    rt,*_=rig();rt.configuration.files=tuple((str(profile),expected) for _ in range(3))
    rt.model.manifest={'files':{str(asset):hashlib.sha256(asset.read_bytes()).hexdigest()}}
    course=tmp_path/'course';course.write_bytes(b'course')
    monkeypatch.setattr(evidence,'source_manifest',lambda _:{'files':{'profile.json':'0'*64},'runtime_artifacts':{}})
    with pytest.raises(ValueError,match='qualification_input_changed'):
        qualification_manifest(rt,candidate,course)


@pytest.mark.parametrize('failure',["exception", "false"])
def test_fault_cursor_keeps_completed_prefix_and_incomplete_on_failure(failure):
    rt,o,_,_,_=rig();rt.events=[];rt.collision_sample=None;rt.status_label='Fault'
    rt.operations.phase='supported_hold';rt.supervisor.session_epoch='session';rt.last_observation=o.original
    rt.faults=[dict(reason=str(i),now_ns=1234,physics_revision=1,sample_ns=1200,simulation_s=.002,details={}) for i in range(2)]
    class Trace:
        def __init__(self,*_):self.attempts=[];self.fail=True
        def record(self,event):return True
        def fault(self,reason,event,**identity):
            self.attempts.append(reason)
            if reason=='1' and self.fail:
                self.fail=False
                if failure=='exception':raise RuntimeError('injected_after_unknown_side_effect')
                return False
            return True
        def close(self):return {'stream_drops':0,'incidents':{'capture_complete':True}}
    rec=MinimalRecords(rt,Recorder(),Path('/unused'),trace_factory=Trace)
    metrics={'owner_completed_ns':3000,'final_revision':2}
    rec.cycle(metrics)
    assert rec.fault_count==(1 if failure=='exception' else 2)
    rec.cycle(metrics)
    assert rec.trace.attempts==(['0','1','1'] if failure=='exception' else ['0','1'])
    assert rec.fault_count==2 and rec.event_drops==1 and not rec.close()['complete']


def test_manifest_pins_in_place_helper_decoder_with_another_candidate(tmp_path):
    import hashlib
    candidate=tmp_path/'other-candidate'
    other=candidate/'operator/camera/control-wire.mjs';other.parent.mkdir(parents=True)
    other.write_text('// distinct selected candidate decoder\n')
    course=tmp_path/'course.json';course.write_text('{}\n');rt,*_=rig()
    asset=tmp_path/'asset';asset.write_bytes(b'asset');digest=hashlib.sha256(asset.read_bytes()).hexdigest()
    rt.configuration.files=tuple((str(asset),digest) for _ in range(3))
    rt.model.manifest={'files':{str(asset):digest}}
    manifest=qualification_manifest(rt,candidate,course)
    executed=Path(__file__).resolve().parents[1]/'neck-follow/candidate/operator/camera/control-wire.mjs'
    assert executed!=other
    assert manifest['source_files_sha256'][str(other)]==hashlib.sha256(other.read_bytes()).hexdigest()
    assert manifest['source_files_sha256'][str(executed)]==hashlib.sha256(executed.read_bytes()).hexdigest()
