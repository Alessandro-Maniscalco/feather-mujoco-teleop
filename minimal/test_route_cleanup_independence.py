"""Offline failure injection: dependency drift must not hide cleanup readback."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import route_qualification as route


def stage_browser_helpers(tmp_path, source):
    """Use real byte-bound helper/decoder relocation, without launching a browser."""
    import shutil
    root=Path(__file__).resolve().parents[1]
    files=('minimal/qualification_browser.mjs','minimal/park_readiness.mjs',
           'neck-follow/candidate/operator/camera/control-wire.mjs')
    paths=[]
    for name in files:
        target=tmp_path/('operator/camera/control-wire.mjs' if name.startswith('neck-follow/') else Path(name).name)
        target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(root/name,target);paths.append(target)
    return {str(p):route.pins.digest(p) for p in (source,*paths)}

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
    binding=stage_browser_helpers(tmp_path,source)
    monkeypatch.setattr(route, 'source_binding', lambda *args: binding)
    monkeypatch.setattr(route, 'runtime_identity', lambda: {})
    monkeypatch.setattr(route.subprocess, 'run', lambda *args, **kwargs: None)
    monkeypatch.setitem(sys.modules, 'cold_endurance', SimpleNamespace(passive_session=lambda *args: {'stamp': {'session_epoch': 'test'}, 'clock_epoch': 'test'}))

    class Child:
        def __init__(self, role): self.role = role; self.returncode = 0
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
    terminate_real = route.terminate
    def track_termination(child):
        if child is not None:terminated.append(child.role)
        return terminate_real(child)
    monkeypatch.setattr(route, 'terminate', track_termination)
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


@pytest.mark.parametrize('cleanup_failure',[None,'browser','proxy'])
def test_successful_mocked_route_keeps_cleanup_and_scoped_pass(tmp_path, monkeypatch,cleanup_failure):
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
    binding=stage_browser_helpers(tmp_path,source)
    monkeypatch.setattr(route, 'source_binding', lambda *args: binding)
    monkeypatch.setattr(route, 'runtime_identity', lambda: {})
    verified=[]
    verify_real=route.verify_browser_binding
    def verify_adapter(adapter,binding):
        verify_real(adapter,binding);verified.append(True)
    monkeypatch.setattr(route,'verify_browser_binding',verify_adapter)
    calls = []
    def run(argv, **kwargs):
        calls.append(argv)
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(route.subprocess, 'run', run)
    monkeypatch.setitem(sys.modules, 'cold_endurance', SimpleNamespace(passive_session=lambda *args: {'stamp': {'session_epoch': 'test'}, 'clock_epoch': 'test'}))
    waited=[];stops=[]
    monkeypatch.setattr(route,'stop_owner',lambda runtime,minimal:stops.append((Path(runtime),Path(minimal))) or 0)
    class Child:
        def __init__(self,role):
            self.role=role;self.returncode=None if cleanup_failure and role in ('owner',cleanup_failure) else 0
        def poll(self):return self.returncode
        def terminate(self):
            if self.role==cleanup_failure:raise PermissionError('synthetic owned termination failure')
            self.returncode=-15
        def wait(self,timeout=None):
            waited.append(self.role)
            if self.role=='browser' and cleanup_failure=='browser':raise route.subprocess.TimeoutExpired('browser',timeout)
            self.returncode=0;return 0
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
    terminate_real = route.terminate
    def track_termination(child):
        if child is not None:terminated.append(child.role)
        return terminate_real(child)
    monkeypatch.setattr(route, 'terminate', track_termination)
    readbacks = []
    monkeypatch.setattr(route, 'cleanup_originals', lambda *args: readbacks.append(True) or {'complete': True})
    args = SimpleNamespace(output=tmp_path/'result', minimal=tmp_path, candidate=tmp_path,
        rtt=0, retained_bytes=0, proxy='proxy', proxy_auditor='auditor', python='python', node='node', owner_cpu=None)
    result = route.route_run(args)
    assert terminated == ['browser', 'proxy'] and result['owner_returncode'] == 0 and 'owner' in waited
    assert readbacks == [True] and result['owned_cleanup'] == {'complete': True}
    assert stops==([(args.output/'runtime',tmp_path)] if cleanup_failure else [])
    if cleanup_failure is not None:
        assert result[cleanup_failure+'_cleanup_error']=="PermissionError('synthetic owned termination failure')"
        if cleanup_failure=='browser':assert result['error'].startswith('TimeoutExpired:')
        assert result['scoped_pass'] is False and result['admission'] is False
        assert 'independent process cleanup failed' in result['readback_error']
        assert json.loads((args.output/'runner-result.json').read_text()) == result
        return
    owner_argv=children[1].argv
    assert owner_argv[owner_argv.index('--seconds')+1]=='240'
    selected=Path(owner_argv[owner_argv.index('--qualification-retention')+1])
    assert json.loads(selected.read_text())==route.pins.moving_retention()
    assert owner_argv[owner_argv.index('--qualification-retention-sha256')+1]==route.pins.digest(selected)
    assert result['storage']['bound_components_mib']['owner_originals']==256
    assert verified==[True,True]  # Real binding checked before launch and after cleanup.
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
    terminate_real = route.terminate
    def track_termination(child):
        terminated.append(child)
        return terminate_real(child)
    monkeypatch.setattr(route, 'terminate', track_termination)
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


def test_real_terminate_handles_absent_exited_and_forced_owned_child():
    import subprocess
    assert route.terminate(None) is None
    class Child:
        def __init__(self,forced=False):self.forced=forced;self.returncode=None;self.calls=[]
        def poll(self):return self.returncode
        def terminate(self):self.calls.append('terminate')
        def kill(self):self.calls.append('kill');self.returncode=-9
        def wait(self,timeout):
            self.calls.append(('wait',timeout))
            if self.forced and self.returncode is None:raise subprocess.TimeoutExpired('child',timeout)
            if self.returncode is None:self.returncode=0
            return self.returncode
    for forced in (False,True):
        child=Child(forced);receipt=route.terminate(child)
        assert receipt=={'returncode':-9 if forced else 0,'forced':forced}
        assert child.calls==(['terminate',('wait',5),'kill',('wait',5)] if forced else ['terminate',('wait',5)])
    exited=Child();exited.returncode=0
    assert route.terminate(exited)=={'returncode':0,'forced':False} and exited.calls==[]


def test_unbound_browser_helper_fails_before_launch_without_fabricating_cleanup(tmp_path,monkeypatch):
    source=tmp_path/'selected-source';source.write_text('original')
    binding=stage_browser_helpers(tmp_path,source)
    helper=tmp_path/'park_readiness.mjs';binding[str(helper)]='0'*64
    monkeypatch.setattr(route,'environment',lambda:{})
    fake=SimpleNamespace(profile=lambda rtt:{},validate=lambda profile:{'listen_port':17891})
    monkeypatch.setattr(route,'module',lambda *args:fake)
    monkeypatch.setattr(route,'compress_proxy',lambda *args:(['proxy.py','audit.py'],{'generated':[]}))
    monkeypatch.setattr(route.pins,'storage_preflight',lambda *args:{})
    monkeypatch.setattr(route,'source_binding',lambda *args:binding)
    monkeypatch.setattr(route,'runtime_identity',lambda:{})
    monkeypatch.setattr(route.subprocess,'run',lambda *args,**kwargs:None)
    launched=[]
    def fail_popen(*args,**kwargs):launched.append(args);raise AssertionError('must not launch')
    monkeypatch.setattr(route.subprocess,'Popen',fail_popen)
    args=SimpleNamespace(output=tmp_path/'result',minimal=tmp_path,candidate=tmp_path,
        rtt=0,retained_bytes=0,proxy='proxy',proxy_auditor='auditor',python='python',node='node',owner_cpu=None)
    result=route.route_run(args)
    assert not launched and result['browser_cleanup'] is None and result['proxy_cleanup'] is None
    assert result['error']=='ValueError:browser helper source manifest binding'
    assert 'source/build/config drift' in result['readback_error']
    assert result['owned_cleanup_error'].startswith('FileNotFoundError:')
    assert result['scoped_pass'] is False and result['admission'] is False
    assert json.loads((args.output/'runner-result.json').read_text())==result


def test_real_terminate_reaps_own_short_lived_subprocess():
    import subprocess
    child=subprocess.Popen([sys.executable,'-B','-c','import time; time.sleep(30)'])
    try:
        receipt=route.terminate(child)
        assert receipt['forced'] is False and receipt['returncode']==-15 and child.poll()==-15
    finally:
        if child.poll() is None:child.kill();child.wait(timeout=5)
