import hashlib, json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import pytest
import g4_campaign as g4
import g4_runner as runner


def motif():
    goal = {'position': [0.2, 0.1, 0.3], 'orientation': [0.0, 0.0, 0.0, 1.0]}
    samples = [dict(time_s=i / 60, phase='moving', l3=False, r3=False,
        left_stick=[0.0, 0.0], right_stick=[0.0, 0.0],
        goals={'left': goal, 'right': goal}) for i in range(10_801)]
    return dict(schema='minimal-moving-endurance-course-v1', duration_s=180,
        source_hz=60, samples=samples)


def test_course_keeps_one_bounded_motif_and_declares_full_counts():
    result = g4.build_course(motif(), motif_ref={'path': '/sealed/motif.json', 'sha256': 'a' * 64})
    assert result['duration_s'] == 7200
    assert result['driver_motion_seconds'] == 7210
    assert len(result['windows_s']) == 240
    assert len(result['motif']['samples']) == 10_801
    assert 'samples' not in result
    assert len(result['event_schedule']) == 99
    assert result['expected'] == dict(cold_starts=30, initial_grabs_per_arm=1,
        paired_tracking_recoveries=50, paired_routine_regrabs=49,
        fresh_grab_acks_per_arm=100, motion_seconds=7200, owner_session_seconds=7350,
        windows_30s=240)
    assert sum(x['counts_as_recovery'] is True for x in result['event_schedule']) == 50
    assert sum(x['counts_as_recovery'] is False for x in result['event_schedule']) == 49
    assert result['resource_bounds'] == g4.RESOURCE_BOUNDS
    assert result['periodic_source']['arm_phase_policy'] == 'original_clutch_pause_resume_at_squeeze_v1'
    assert g4.validate_course(result)


def test_course_requires_explicit_prospective_clutch_phase_policy():
    result = g4.build_course(motif(), motif_ref={'path': '/sealed/motif.json', 'sha256': 'a' * 64})
    for policy in (None, 'wall_clock', 'pause_until_ack'):
        result['periodic_source']['arm_phase_policy'] = policy
        with pytest.raises(ValueError):
            g4.validate_course(result)


def test_course_rejects_wrong_duration_or_moving_controls():
    source = g4.build_course(motif(), motif_ref={'path': '/sealed/motif.json', 'sha256': 'a' * 64})
    source['duration_s'] = 7199
    with pytest.raises(ValueError, match='exact_7200s'):
        g4.validate_course(source)
    bad = motif(); bad['samples'][100]['l3'] = True
    with pytest.raises(ValueError, match='original_direct_stick'):
        g4.build_course(bad, motif_ref={'path': '/sealed/motif.json', 'sha256': 'a' * 64})


def test_retention_is_exact_and_keeps_default_cap_separate(tmp_path):
    profile = g4.retention(); path = tmp_path / 'g4-retention.json'
    path.write_text(json.dumps(profile))
    pin = hashlib.sha256(path.read_bytes()).hexdigest()
    assert g4.load_retention(path, pin) == profile
    assert g4.retention_bytes(profile) == 17 * 1024**3//2 + 16 * 1024**2
    assert json.loads(Path(g4.__file__).with_name('g4_retention.json').read_text())==profile
    assert (profile['originals_quota_bytes'],profile['journals_quota_bytes'],profile['browser_retained_allowance_bytes'])==(6*1024**3,5*1024**3//4,5*1024**3//4)
    assert profile['originals_compression']==profile['journals_compression']=='xz'
    assert profile['browser_gzip_level']==6
    assert profile['reserve_bytes']==8*1024**3 and profile['safety_bytes']==16*1024**2
    assert profile['motion_seconds'] == 7200 and profile['session_seconds'] == 7350
    profile['journals_quota_bytes'] -= 1
    path.write_text(json.dumps(profile)); pin = hashlib.sha256(path.read_bytes()).hexdigest()
    with pytest.raises(ValueError, match='exact_prospective_g4'):
        g4.load_retention(path, pin)


def test_storage_preflight_includes_actual_caps_reserve_and_safety(tmp_path, monkeypatch):
    profile = g4.retention()
    required = profile['reserve_bytes'] + profile['safety_bytes'] + g4.retention_bytes(profile)
    monkeypatch.setattr(g4.shutil, 'disk_usage', lambda _: SimpleNamespace(free=required))
    report = g4.storage_preflight(tmp_path / 'not-created' / 'run', profile)
    assert report['required_free_bytes'] == required
    monkeypatch.setattr(g4.shutil, 'disk_usage', lambda _: SimpleNamespace(free=required - 1))
    with pytest.raises(ValueError, match='g4_retention_plus_8_gib'):
        g4.storage_preflight(tmp_path, profile)


def test_cold_audit_requires_all_thirty_original_receipts(tmp_path,monkeypatch):
    from types import SimpleNamespace
    monkeypatch.setattr(g4.shutil,"disk_usage",lambda _:SimpleNamespace(free=64*1024**3))
    cases = [tmp_path / f'case-{i:02d}' for i in range(30)]
    case_rows=[];readbacks=[];retained=[]
    for i,case in enumerate(cases):
        case.mkdir()
        source=case/'source-before.json';source.write_text('same pinned source\n')
        case_result=case/'case-result.json';case_result.write_text('{}\n')
        preview=case/'runtime'/'preview-result.json';preview.parent.mkdir();preview.write_text('{}\n')
        for file in (source,case_result,preview):
            stat=file.stat();retained.append(dict(path=str(file),logical_bytes=stat.st_size,
                allocated_bytes=stat.st_blocks*512,sha256=g4.digest(file)))
        sid=f'session-{i}';readbacks.append(dict(passed=True,session_id=sid))
        case_rows.append(dict(case_directory=str(case),session_id=sid,source_clock_epoch=f'clock-{i}',
            host_boot_id='one-boot',process=dict(pid=100+i,start_ticks=1000+i),scope_id=f'scope-{i}',
            source_manifest=g4.reference(source),case_result=g4.reference(case_result),
            preview_result=g4.reference(preview),readback_index=i))
    receipt=tmp_path/'campaign-receipt.json';receipt.write_text('{}\n')
    device=cases[0].stat().st_dev
    good = dict(schema='minimal-current-thirty-cold-audit-v1', complete=True, count=30,
        execution_receipts=[g4.reference(receipt)], case_receipts=case_rows, original_readbacks=readbacks,
        retained_storage=dict(case_count=30,
            logical_bytes=sum(row['logical_bytes'] for row in retained),
            allocated_bytes=sum(row['allocated_bytes'] for row in retained), file_count=len(retained),
            device_id=device, case_directories=[str(case) for case in cases], files=retained))
    try:
        assert g4.verify_cold_campaign(good)
        profile_path = Path(__file__).parent / 'g4_retention.json'
        pin = g4.digest(profile_path)
        report = g4.verify_campaign_retention(profile_path, pin, good, storage_path=tmp_path)
        assert report['cold_audit']['retained_allocated_bytes'] == good['retained_storage']['allocated_bytes']
        broken=json.loads(json.dumps(good));broken['retained_storage']['case_directories'].pop()
        with pytest.raises(ValueError, match='actual_retained_cold_bytes'):
            g4.verify_cold_campaign(broken)
        good['count'] = 29
        with pytest.raises(ValueError, match='complete_30_original'):
            g4.verify_cold_campaign(good)
    finally:
        for case in cases:
            for file in sorted(case.rglob('*'),reverse=True):
                if file.is_file():file.unlink()
                elif file.is_dir():file.rmdir()
            case.rmdir()
        receipt.unlink(missing_ok=True)


def test_effective_browser_dependency_binding_pins_override_paths_and_bytes(tmp_path):
    playwright=tmp_path/'playwright.mjs';playwright.write_bytes(b'playwright-module-v1')
    chromium=tmp_path/'chrome';chromium.write_bytes(b'chromium-executable-v1');chromium.chmod(0o755)
    env={'TELEOP_PLAYWRIGHT_MODULE':str(playwright),'TELEOP_CHROMIUM':str(chromium)}
    first=runner.browser_dependency_binding(env)
    assert first['playwright_module']['resolved_path']==str(playwright.resolve())
    assert first['chromium_executable']['resolved_path']==str(chromium.resolve())
    assert first['playwright_module']['sha256']==hashlib.sha256(playwright.read_bytes()).hexdigest()
    assert first['chromium_executable']['sha256']==hashlib.sha256(chromium.read_bytes()).hexdigest()
    child_env=runner.browser_child_environment({'KEEP':'value'},first)
    assert child_env=={'KEEP':'value','TELEOP_PLAYWRIGHT_MODULE':str(playwright.resolve()),
        'TELEOP_CHROMIUM':str(chromium.resolve())}
    playwright.write_bytes(b'playwright-module-v2')
    assert runner.browser_dependency_binding(env)!=first


def test_runtime_identity_is_checked_against_prepared_file_reference(tmp_path):
    path=tmp_path/'runtime-identity-before.json';path.write_text('{"python":"pinned"}\n')
    reference=runner.pins.reference(path)
    assert runner.load_pinned_runtime_identity(path,reference)=={'python':'pinned'}
    path.write_text('{"python":"changed"}\n')
    with pytest.raises(ValueError,match='prepared_runtime_identity_reference_changed'):
        runner.load_pinned_runtime_identity(path,reference)


def test_served_asset_identity_pins_routes_client_bundle_and_generated_module():
    assets={'/app.mjs':(b'export const app=1;','text/javascript'),
        '/client-build.mjs':(b'export const CLIENT_BUNDLE="123";','text/javascript')}
    def identity(rows):
        expected=rows['/client-build.mjs'][0]
        return dict(client_protocol='test-v1',client_bundle='123'),expected
    first=runner.served_asset_identity(assets,identity)
    assert first['count']==2 and first['client_bundle']=='123'
    assert first['routes']['/app.mjs']['sha256']==hashlib.sha256(assets['/app.mjs'][0]).hexdigest()
    changed={**assets,'/app.mjs':(b'export const app=2;','text/javascript')}
    assert runner.served_asset_identity(changed,identity)!=first


def test_observed_client_bundle_is_compared_when_browser_emits_it():
    expected='a'*64
    with pytest.raises(ValueError,match='observed_served_client_bundle_required'):
        runner.verify_client_bundle_observation({'events':[]},expected)
    assert runner.verify_client_bundle_observation(
        {'events':[{'client_bundle':expected}]},expected)['observed_available'] is True
    with pytest.raises(ValueError,match='observed_served_client_bundle_mismatch'):
        runner.verify_client_bundle_observation({'client_bundle':'b'*64},expected)


class FakeProcess:
    def __init__(self,returncode=None):self.returncode=returncode;self.signals=[];self.terminated=False;self.killed=False
    def poll(self):return self.returncode
    def send_signal(self,value):self.signals.append(value);self.returncode=0
    def wait(self,timeout=None):
        if self.returncode is None:self.returncode=0
        return self.returncode
    def terminate(self):self.terminated=True;self.returncode=-15
    def kill(self):self.killed=True;self.returncode=-9


def test_startup_cleanup_signals_exact_launcher_without_service_receipt(tmp_path,monkeypatch):
    runtime=tmp_path/'runtime';runtime.mkdir();process=FakeProcess()
    monkeypatch.setattr(runner.route,'stop_owner',lambda *_:pytest.fail('no service receipt exists'))
    result=runner.cleanup_owner(process,runtime,tmp_path)
    assert result['mode']=='launcher_sigint_before_service_receipt'
    assert result['launcher_signal']=='SIGINT' and process.returncode==0
    assert len(process.signals)==1


def test_owner_cleanup_uses_exact_service_receipt_and_skips_launcher_signal(tmp_path,monkeypatch):
    runtime=tmp_path/'runtime';runtime.mkdir();(runtime/'service-command.json').write_text('{}\n')
    process=FakeProcess();calls=[]
    monkeypatch.setattr(runner.route,'stop_owner',lambda path,minimal:calls.append((path,minimal)) or 0)
    result=runner.cleanup_owner(process,runtime,tmp_path)
    assert result['mode']=='exact_owner_service_stop' and result['service_stop_returncode']==0
    assert calls==[(runtime,tmp_path)] and process.signals==[]


def test_successfully_exited_owner_is_not_stopped_again(tmp_path,monkeypatch):
    process=FakeProcess(returncode=0)
    monkeypatch.setattr(runner.route,'stop_owner',lambda *_:pytest.fail('natural owner exit needs no Stop'))
    assert runner.cleanup_owner(process,tmp_path,tmp_path)==dict(mode='already_exited',returncode=0)


def test_natural_owner_wait_keeps_one_hz_samples_until_deadline_exit():
    now=[0.0];samples=[]
    class TimedProcess:
        returncode=None
        def poll(self):return 0 if now[0]>=3 else None
    process=TimedProcess()
    def sleep(seconds):now[0]+=seconds
    count=runner.wait_until_exit(process,deadline=5,sample=lambda:samples.append(now[0]),
        max_observations=6,deadline_reason='natural_deadline',clock=lambda:now[0],sleep=sleep)
    assert count==3 and samples==[0.0,1.0,2.0]


def test_natural_owner_wait_has_a_hard_observation_cap():
    now=[0.0];samples=[]
    class NeverExits:
        def poll(self):return None
    def sleep(seconds):now[0]+=seconds
    with pytest.raises(ValueError,match='bounded_original_resource_observations'):
        runner.wait_until_exit(NeverExits(),deadline=5,sample=lambda:samples.append(now[0]),
            max_observations=2,deadline_reason='natural_deadline',clock=lambda:now[0],sleep=sleep)
    assert samples==[0.0,1.0,2.0]


def test_successful_owner_must_reach_natural_session_deadline():
    ready={'original_ns':1_000}
    assert runner.verify_natural_owner_exit(ready,ready['original_ns']+7350*10**9)
    with pytest.raises(ValueError,match='owner_exited_before_7350s_natural_deadline'):
        runner.verify_natural_owner_exit(ready,ready['original_ns']+7349*10**9)
