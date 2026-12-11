"""Staged process and browser paths use the selected installation."""
from pathlib import Path
from types import SimpleNamespace
import inspect
import json
import os
import shutil
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
CANDIDATE = HERE.parent / 'neck-follow/candidate'
sys.path[:0] = [str(HERE), str(CANDIDATE / 'src'), str(CANDIDATE / 'tools')]
import attended
import preview
from native_driver import sdk
from operator_view import browser_assets
from teleop_v2 import lifetime
from teleop_v2 import loopback
from teleop_v2.loopback import LoopbackTransport


def test_owned_launch_uses_invoking_interpreter_and_path(tmp_path, monkeypatch):
    monkeypatch.setenv('PATH', '/chosen/bin:/usr/bin')
    args = SimpleNamespace(seconds=10, output=tmp_path / 'output')
    unit = 'teleop-v2-operator-parent-' + 'a' * 32 + '.service'
    owner = attended.owner_arguments(args, CANDIDATE, HERE / 'preview.py')
    parent = attended.parent_command(args, CANDIDATE, HERE / 'preview.py', unit)
    assert owner[0] == sys.executable and parent[parent.index('-B') - 1] == sys.executable
    assert '--setenv=PATH=/chosen/bin:/usr/bin' in parent
    assert '--property=KillMode=control-group' in parent
    assert '--property=RuntimeMaxSec=55s' in parent
    assert not any('enable' in item.lower() for item in owner)

    command = lifetime.service_command([sys.executable, '-c', 'pass'], tmp_path, max_runtime_s=10)
    assert '--setenv=PATH=/chosen/bin:/usr/bin' in command
    assert '--setenv=PYTHONPATH=' + str(CANDIDATE / 'src') in command
    assert '--property=KillMode=control-group' in command
    assert '--property=RuntimeMaxSec=10s' in command


def test_unattended_preview_passes_current_interpreter_to_both_processes(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(sys, 'platform', 'linux')
    monkeypatch.setattr(sys, 'executable', '/opt/test-custom-python')
    monkeypatch.setattr(sys, 'argv', ['preview.py', '--candidate', str(CANDIDATE),
                                    '--output', str(tmp_path / 'preview'), '--seconds', '10'])
    monkeypatch.setattr(preview.subprocess, 'run', lambda command: calls.append(command) or SimpleNamespace(returncode=0))
    assert preview.main() == 0
    command = calls[0]
    assert command[0] == sys.executable
    assert command[command.index('--') + 1] == sys.executable
    assert '--owner' in command and '--candidate' in command


def test_macos_preview_passes_interpreter_and_network_options(tmp_path, monkeypatch):
    import macos_owner

    calls = []
    output = tmp_path / 'preview'
    tls = tmp_path / 'lan.json'
    monkeypatch.setattr(sys, 'platform', 'darwin')
    monkeypatch.setattr(sys, 'argv', ['preview.py', '--candidate', str(CANDIDATE),
                                    '--output', str(output), '--seconds', '30',
                                    '--lan-tls', str(tls)])
    monkeypatch.setattr(macos_owner, 'launch',
                        lambda command, output, **options: calls.append((command, output, options)) or 0)
    assert preview.main() == 0
    [(command, actual_output, options)] = calls
    assert command[0] == sys.executable
    assert '--owner' in command and command[command.index('--lan-tls') + 1] == str(tls)
    assert actual_output == output and options == {'max_seconds': 60}


def test_browser_assets_come_from_selected_candidate_and_fail_if_missing(tmp_path):
    candidate = tmp_path / 'candidate'
    shutil.copytree(CANDIDATE / 'operator/camera', candidate / 'operator/camera')
    with pytest.raises(FileNotFoundError):
        browser_assets(candidate)
    vendor = candidate / 'operator/preview/node_modules/three/build'
    vendor.mkdir(parents=True)
    (vendor.parent / 'package.json').write_text(json.dumps({'version': '0.186.1'}))
    (candidate / 'operator/preview/package-lock.json').write_text(json.dumps({'packages': {'node_modules/three': {'version': '0.186.1'}}}))
    (vendor / 'three.module.js').write_bytes(b'candidate module')
    (vendor / 'three.core.js').write_bytes(b'candidate core')
    assets = browser_assets(candidate)
    assert assets['/vendor/three.module.js'][0] == b'candidate module'
    assert assets['/vendor/three.core.js'][0] == b'candidate core'
    (vendor.parent / 'package.json').write_text(json.dumps({'version': '0.0.0'}))
    with pytest.raises(ValueError, match='three_version_lock_mismatch'):
        browser_assets(candidate)


def test_browser_assets_reject_vendor_symlink_outside_candidate(tmp_path):
    candidate = tmp_path / 'candidate'
    shutil.copytree(CANDIDATE / 'operator/camera', candidate / 'operator/camera')
    vendor = candidate / 'operator/preview/node_modules/three/build'
    vendor.parent.mkdir(parents=True)
    outside = tmp_path / 'outside'
    outside.mkdir()
    vendor.symlink_to(outside, target_is_directory=True)
    with pytest.raises(ValueError, match='three_vendor_outside_candidate'):
        browser_assets(candidate)


def test_owned_helper_ignores_foreign_pythonpath(tmp_path):
    foreign = tmp_path / 'foreign/teleop_v2'
    foreign.mkdir(parents=True)
    (foreign / '__init__.py').write_text("raise RuntimeError('wrong checkout imported')\n")
    env = {**os.environ, 'PYTHONPATH': str(foreign.parent)}
    result = subprocess.run([sys.executable, '-B', str(CANDIDATE / 'tools/run_owned.py'), '--help'],
                            env=env, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert '--receipt-dir' in result.stdout


def test_missing_or_relative_livekit_fails_before_resources(tmp_path, monkeypatch):
    monkeypatch.setenv('PATH', str(tmp_path))
    monkeypatch.setattr(loopback, '_ports_free', lambda: pytest.fail('ports were checked'))
    output = tmp_path / 'owned-output'
    with pytest.raises(RuntimeError, match='livekit_server_not_found_on_service_PATH'):
        LoopbackTransport(output)
    assert not output.exists()
    binary = tmp_path / 'livekit-server'
    binary.write_bytes(b'not an executed test executable')
    binary.chmod(0o755)
    selected = loopback.resolve_server('livekit-server')
    assert selected['path'] == str(binary) and len(selected['sha256']) == 64
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('PATH', '.')
    with pytest.raises(RuntimeError, match='livekit_server_not_found_on_service_PATH'):
        loopback.resolve_server('livekit-server')


def test_livekit_default_and_missing_compiler_are_explicit(monkeypatch):
    assert inspect.signature(LoopbackTransport).parameters['server_path'].default == 'livekit-server'
    source = HERE / 'build/native-driver/driver.so'
    original = source.read_bytes() if source.exists() else None
    monkeypatch.setattr(sdk.shutil, 'which', lambda _: None)
    with pytest.raises(RuntimeError, match='C compiler not found'):
        sdk.build()
    assert (source.read_bytes() if source.exists() else None) == original
