"""Synthetic runner outcomes: cleanup evidence must survive failed validation."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


import g4_runner as runner


@pytest.mark.parametrize('online,source_drift,cleanup_failure,browser_failure,reader_failure,formal,owner_failure', [
    (False, True, False, False, False, False, False),
    (False, True, True, False, False, False, False),
    (False, False, True, False, False, False, False),
    (False, False, False, False, False, False, False),
    (True, False, False, False, False, False, False),
    (True, True, False, False, False, False, False),
    (False, False, False, True, False, False, False),
    (False, False, False, False, True, False, False),
    (True, False, False, False, True, False, False),
    (False, False, False, False, False, True, False),
    (True, False, False, False, False, True, False),
    (False, False, False, False, False, False, True),
])
def test_g4_independent_cleanup(tmp_path, monkeypatch, online, source_drift, cleanup_failure, browser_failure, reader_failure, formal, owner_failure):
    out = tmp_path / 'run'
    out.mkdir()
    node = tmp_path / 'node'
    node.write_text('synthetic node')
    node.chmod(0o755)
    def ref(path): return {'path': str(path), 'sha256': 'test'}
    for name, value in [('source-before.json', {}), ('runtime-identity-before.json', {}),
                        ('storage-preflight.json', {}), ('g4-course.json', {'resource_bounds': {}})]:
        (out / name).write_text(json.dumps(value))
    preparation = dict(owner_cpu=2, diagnostic_seconds=None if formal else 90, motion_seconds=7200 if formal else 90,
        browser_source_target_seconds=7210 if formal else 90, owner_session_seconds=7350,
        node_executable={'invoked_path': str(node), 'resolved_file': ref(node)},
        source_before=ref(out/'source-before.json'), course=ref(out/'g4-course.json'),
        preflight=ref(out/'storage-preflight.json'), runtime_identity_before=ref(out/'runtime-identity-before.json'),
        retention=ref(out/'retention.json'), browser_dependencies={},
        browser_assets={'vendor_root': str(tmp_path), 'count': 1, 'routes': ['a'],
                        'route_identity': {'client_bundle': 'bundle'}},
        owner_argv=['owner'], browser_argv=['browser'], cold_audit=ref(out/'cold-audit.json'))
    (out/'g4-preparation.json').write_text(json.dumps(preparation))
    (out/'cold-audit.json').write_text('{}')
    monkeypatch.setattr(runner.pins, 'reference', ref)
    monkeypatch.setattr(runner.pins, 'verify', lambda value: Path(value['path']))
    monkeypatch.setattr(runner, 'load_pinned_runtime_identity', lambda *args: {})
    monkeypatch.setattr(runner.route, 'environment', lambda: {})
    monkeypatch.setattr(runner.route, 'runtime_identity', lambda: {})
    checks = []
    def unchanged(_before):
        checks.append(True)
        if source_drift and len(checks) == 2: raise ValueError('synthetic source drift')
    monkeypatch.setattr(runner.route, 'unchanged', unchanged)
    monkeypatch.setattr(runner, 'complete_browser_dependency_binding', lambda *args: {})
    monkeypatch.setattr(runner, 'load_served_assets', lambda *args: ({'a': {}}, {'client_bundle': 'bundle'}))
    monkeypatch.setattr(runner, 'owner_argv', lambda **kwargs: ['owner'])
    monkeypatch.setattr(runner, 'browser_argv', lambda **kwargs: ['browser'])
    monkeypatch.setattr(runner.g4, 'load_retention', lambda *args: {'retention_mode': 'rolling60' if online else 'test'})
    monkeypatch.setattr(runner.g4, 'storage_preflight', lambda *args: {})
    monkeypatch.setattr(runner.g4, 'verify_campaign_retention', lambda *args, **kwargs: {})
    monkeypatch.setattr(runner, 'owner_wait_deadline_ns', lambda *args: runner.time.monotonic_ns()+1_000_000_000)
    natural_exits = []
    monkeypatch.setattr(runner, 'verify_natural_owner_exit', lambda *args: natural_exits.append(True))
    monkeypatch.setattr(runner, 'browser_child_environment', lambda env, _binding: env)
    monkeypatch.setattr(runner, 'verify_client_bundle_observation', lambda *args: {'ok': True})
    class Child:
        def __init__(self, role): self.role=role;self.returncode=None;self.pid=os.getpid()
        def poll(self): return self.returncode
        def wait(self, timeout=None):
            self.returncode=1 if self.role=='validator' and reader_failure else 0
            return self.returncode
    children = []
    def popen(argv, **kwargs):
        role = 'owner' if argv == ['owner'] else 'browser' if argv == ['browser'] else 'validator'
        if role=='validator':
            assert argv[:3]==[sys.executable, '-B', str(HERE/'read_g4_campaign.py')]
        child=Child(role);children.append(child);return child
    monkeypatch.setattr(runner.subprocess, 'Popen', popen)
    def wait_file(path, owner, seconds):
        path.parent.mkdir(parents=True, exist_ok=True)
        (path.parent/'owner-start.json').write_text(json.dumps({'owner_pid': os.getpid()}))
        return {'original_ns': runner.time.monotonic_ns()}
    monkeypatch.setattr(runner.route, 'wait_file', wait_file)
    def wait_until_exit(browser, **kwargs):
        browser.returncode=1 if browser_failure and browser.role=='browser' else 0
        if browser.role=='browser':
            (out/'browser').mkdir()
            (out/'browser/browser-result.json').write_text(json.dumps({'verdict': 'Pass browser stimulus only' if formal else 'Pass diagnostic stimulus only'}))
        return 1
    monkeypatch.setattr(runner, 'wait_until_exit', wait_until_exit)
    owner_cleanup = []
    def reap(owner, *args):
        owner_cleanup.append(True)
        if owner_failure: raise RuntimeError('synthetic owner cleanup failure')
        owner.returncode=0
        return {'mode': 'already_exited', 'returncode': 0}
    monkeypatch.setattr(runner, 'cleanup_owner', reap)
    terminated = []
    monkeypatch.setattr(runner.route, 'terminate', lambda child: terminated.append(child.role) or {'returncode': child.returncode})
    reads = []
    def read_cleanup(*args):
        reads.append(True)
        if cleanup_failure: raise ValueError('synthetic original cleanup failure')
        return {'complete': True}
    monkeypatch.setattr(runner.route, 'cleanup_originals', read_cleanup)
    monkeypatch.setattr(runner, 'publish_closed_inputs', lambda *args, **kwargs: {'closed': True})
    reader_calls=[]
    def read_originals(argv, **kwargs):
        assert argv[:3]==[sys.executable, '-B', str(HERE/'read_g4_campaign.py')]
        reader_calls.append(argv)
        (out/'g4-readback.json').write_text('{}')
        return SimpleNamespace(returncode=1 if reader_failure else 0)
    monkeypatch.setattr(runner.subprocess, 'run', read_originals)
    result=runner.run(candidate=tmp_path, minimal=HERE, output=out, owner_cpu=2)
    assert result == json.loads((out/'g4-runner-result.json').read_text())
    assert terminated == ['browser'] and owner_cleanup
    if owner_failure:
        assert 'synthetic owner cleanup failure' in result['error'] and 'synthetic owner cleanup failure' in result['owner_cleanup_error']
    else:
        assert result['owner_returncode'] == 0
    assert result['admission'] is False
    assert reads == [True]
    if cleanup_failure:
        assert result['owned_cleanup_error'] == 'ValueError: synthetic original cleanup failure'
    else:
        assert result['owned_cleanup'] == {'complete': True}
    if source_drift:
        assert 'synthetic source drift' in result['readback_error'] and result['scoped_pass'] is False
    elif browser_failure or owner_failure:
        assert 'G4_browser_or_owner_execution_failed' in result['readback_error'] and result['scoped_pass'] is False
    elif cleanup_failure:
        assert result['readback_error'] == 'ValueError: synthetic original cleanup failure' and result['scoped_pass'] is False
    elif reader_failure:
        assert 'bounded_independent_g4_original_reader_failed' in result['readback_error'] and result['scoped_pass'] is False
        assert result['reader_returncode'] == 1
    else:
        assert result['source_unchanged'] is True and result['scoped_pass'] is True
        assert result['reader_returncode'] == 0
        expected = ('Pass scoped G4 rolling evidence; root review/admission still required' if online else 'Pass scoped G4 originals; root review/admission still required') if formal else 'Not admitted;90s recording diagnostic only'
        assert result['g4'] == expected
        if formal: assert natural_exits == [True] and result['owner_shutdown_mode'] == 'natural_exit'
        assert (len(reader_calls) == 0 if online else len(reader_calls) == 1)
        if online: assert result['online_validator_returncode'] == 0 and result['closed_inputs'] == {'closed': True}
