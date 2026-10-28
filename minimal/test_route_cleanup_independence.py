"""Offline failure injection: dependency drift must not hide cleanup readback."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import route_qualification as route

@pytest.fixture(autouse=True)
def mocked_profile_loader(monkeypatch):
    # Existing tests mock pins.verify to ignore generated fixture references;
    # keep that mock from masking actual profile loading, which has separate tests.
    monkeypatch.setattr(route.pins, 'load_moving_retention', lambda *args, **kwargs: route.pins.moving_retention())


@pytest.mark.parametrize('cleanup_fails,source_drift', [(False, True), (True, True), (True, False)])
def test_source_drift_and_independent_cleanup(tmp_path, monkeypatch, cleanup_fails, source_drift):
    source = tmp_path / 'selected-source'
    source.write_text('original')
    monkeypatch.setattr(route, 'environment', lambda: {})
    fake = SimpleNamespace(profile=lambda rtt: {}, validate=lambda profile: {'listen_port': 17891}, ready=lambda *args: None)
    monkeypatch.setattr(route, 'module', lambda *args: fake)
    monkeypatch.setattr(route, 'compress_proxy', lambda *args: (['proxy.py', 'audit.py'], {'generated': []}))
    monkeypatch.setattr(route.pins, 'storage_preflight', lambda *args: {})
    monkeypatch.setattr(route.pins, 'verify', lambda *args: None)
    monkeypatch.setattr(route, 'source_binding', lambda *args: {str(source): route.pins.digest(source)})
    monkeypatch.setattr(route, 'runtime_identity', lambda: {})
    monkeypatch.setattr(route.subprocess, 'run', lambda *args, **kwargs: None)
    monkeypatch.setattr(route, 'adapt_browser', lambda *args: {'generated': {}})
    monkeypatch.setitem(sys.modules, 'cold_endurance', SimpleNamespace(passive_session=lambda *args: {'stamp': {'session_epoch': 'test'}, 'clock_epoch': 'test'}))

    class Child:
        def __init__(self, role): self.role = role
        def poll(self): return 0
        def wait(self, timeout=None):
            if self.role == 'browser' and source_drift: source.write_text('changed')
            return 0
    children = []
    def popen(*args, **kwargs):
        child = Child(['proxy', 'owner', 'browser'][len(children)])
        child.argv = args[0]
        children.append(child)
        return child
    monkeypatch.setattr(route.subprocess, 'Popen', popen)
    def wait_file(path, process, seconds):
        if process.role == 'owner':
            path.parent.mkdir(parents=True, exist_ok=True)
            (path.parent / 'owner-start.json').write_text(json.dumps({'owner_pid': os.getpid(), 'scope_id': 'test'}))
            return {'original_ns': route.time.monotonic_ns()}
        return {}
    monkeypatch.setattr(route, 'wait_file', wait_file)
    terminated = []
    monkeypatch.setattr(route, 'terminate', lambda child: terminated.append(child.role) or {'returncode': 0})
    readbacks = []
    def cleanup(*args):
        readbacks.append(True)
        if cleanup_fails: raise ValueError('synthetic cleanup readback failure')
        return {'complete': True}
    monkeypatch.setattr(route, 'cleanup_originals', cleanup)
    args = SimpleNamespace(output=tmp_path/'result', minimal=tmp_path, candidate=tmp_path,
        rtt=0, retained_bytes=0, proxy='proxy', proxy_auditor='auditor', python='python', node='node', owner_cpu=None)
    result = route.route_run(args)
    assert terminated == ['browser', 'proxy'] and result['owner_returncode'] == 0
    assert result['scoped_pass'] is False
    assert ('source/build/config drift' if source_drift else 'independent owned cleanup readback failed') in result['readback_error']
    assert json.loads((args.output/'runner-result.json').read_text()) == result
    assert readbacks == [True]
    if cleanup_fails:
        assert 'synthetic cleanup readback failure' in result['owned_cleanup_error']
    else:
        assert result['owned_cleanup'] == {'complete': True}


def test_successful_mocked_route_keeps_cleanup_and_scoped_pass(tmp_path, monkeypatch):
    import gzip
    monkeypatch.setattr(route, 'environment', lambda: {})
    source = tmp_path / 'selected-source'
    source.write_text('original')
    audit_calls = []
    fake = SimpleNamespace(
        profile=lambda rtt: {}, validate=lambda profile: {'listen_port': 17891},
        ready=lambda *args: None,
        audit_proxy=lambda *args: audit_calls.append(True) or {'complete': True})
    monkeypatch.setattr(route, 'module', lambda *args: fake)
    monkeypatch.setattr(route, 'compress_proxy', lambda *args: (['proxy.py', 'audit.py'], {'generated': []}))
    monkeypatch.setattr(route.pins, 'storage_preflight', lambda *args: {})
    monkeypatch.setattr(route.pins, 'verify', lambda *args: None)
    monkeypatch.setattr(route, 'source_binding', lambda *args: {str(source): route.pins.digest(source)})
    monkeypatch.setattr(route, 'runtime_identity', lambda: {})
    calls = []
    def run(argv, **kwargs):
        calls.append(argv)
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(route.subprocess, 'run', run)
    monkeypatch.setattr(route, 'adapt_browser', lambda *args: {'generated': {}})
    monkeypatch.setitem(sys.modules, 'cold_endurance', SimpleNamespace(passive_session=lambda *args: {'stamp': {'session_epoch': 'test'}, 'clock_epoch': 'test'}))
    class Child:
        def __init__(self, role): self.role = role
        def poll(self): return 0
        def wait(self, timeout=None): return 0
    children = []
    def popen(*args, **kwargs):
        child = Child(['proxy', 'owner', 'browser'][len(children)])
        child.argv = args[0]
        children.append(child)
        return child
    monkeypatch.setattr(route.subprocess, 'Popen', popen)
    def wait_file(path, process, seconds):
        if process.role == 'owner':
            path.parent.mkdir(parents=True, exist_ok=True)
            (path.parent / 'owner-start.json').write_text(json.dumps({'owner_pid': os.getpid(), 'scope_id': 'test'}))
            (path.parent / 'preview-result.json').write_text(json.dumps({'route': {'capture_epoch': 'capture'}}))
            browser = path.parent.parent / 'browser'
            browser.mkdir()
            with gzip.open(browser / 'browser-originals.jsonl.gz', 'wt') as stream:
                stream.write(json.dumps({'markers': [{'name': 'ready', 'session_epoch': 'test'}]}) + '\n')
            return {'original_ns': route.time.monotonic_ns()}
        return {}
    monkeypatch.setattr(route, 'wait_file', wait_file)
    terminated = []
    monkeypatch.setattr(route, 'terminate', lambda child: terminated.append(child.role) or {'returncode': 0})
    readbacks = []
    monkeypatch.setattr(route, 'cleanup_originals', lambda *args: readbacks.append(True) or {'complete': True})
    args = SimpleNamespace(output=tmp_path/'result', minimal=tmp_path, candidate=tmp_path,
        rtt=0, retained_bytes=0, proxy='proxy', proxy_auditor='auditor', python='python', node='node', owner_cpu=None)
    result = route.route_run(args)
    assert terminated == ['browser', 'proxy'] and result['owner_returncode'] == 0
    assert readbacks == [True] and result['owned_cleanup'] == {'complete': True}
    owner_argv=children[1].argv
    assert owner_argv[owner_argv.index('--seconds')+1]=='240'
    selected=Path(owner_argv[owner_argv.index('--qualification-retention')+1])
    assert json.loads(selected.read_text())==route.pins.moving_retention()
    assert owner_argv[owner_argv.index('--qualification-retention-sha256')+1]==route.pins.digest(selected)
    assert result['storage']['bound_components_mib']['owner_originals']==256
    assert audit_calls == [True] and result['proxy_readback'] == {'complete': True}
    assert len(calls) == 2 and calls[-1][2].endswith('read_g34_course.py')
    assert result['normal_reader_returncode'] == 0
    assert result['source_unchanged'] is True and result['scoped_pass'] is True
    assert result['admission'] is False and result['native_capture_epoch'] == 'capture'
    assert 'error' not in result and 'readback_error' not in result
    assert json.loads((args.output/'runner-result.json').read_text()) == result


def test_early_preflight_failure_retains_original_and_cleanup_errors(tmp_path, monkeypatch):
    monkeypatch.setattr(route, 'environment', lambda: {})
    def fail_module(*args):
        raise ValueError('synthetic preflight failure')
    monkeypatch.setattr(route, 'module', fail_module)
    terminated = []
    monkeypatch.setattr(route, 'terminate', lambda child: terminated.append(child) or None)
    args = SimpleNamespace(output=tmp_path/'result', minimal=tmp_path, candidate=tmp_path,
        rtt=0, retained_bytes=0, proxy='proxy', proxy_auditor='auditor', python='python', node='node', owner_cpu=None)
    result = route.route_run(args)
    assert result['error'] == 'ValueError:synthetic preflight failure'
    assert result['owned_cleanup_error'].startswith('FileNotFoundError:')
    assert 'launch-result.json' in result['owned_cleanup_error']
    assert 'independent owned cleanup readback failed' in result['readback_error']
    assert result['scoped_pass'] is False and result['admission'] is False
    assert terminated == [None, None]
    assert json.loads((args.output/'runner-result.json').read_text()) == result
