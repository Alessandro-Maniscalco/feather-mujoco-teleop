"""The loopback probes select their own executable and retain setup evidence."""
import hashlib
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "src"))
import qualify_rendering
import qualify_transport


@pytest.mark.parametrize("probe", ["transport", "rendering"])
def test_missing_server_preserves_setup_output(monkeypatch, tmp_path, probe):
    monkeypatch.setenv("PATH", str(tmp_path))
    monkeypatch.setattr(qualify_transport.importlib.metadata, "version", lambda _name: "test")
    monkeypatch.setattr(qualify_transport, "_free_ports", lambda: [])
    monkeypatch.setattr(qualify_rendering, "_free_ports", lambda: [])
    monkeypatch.setattr(qualify_transport.subprocess, "run", lambda *a, **kw:
                        SimpleNamespace(stdout="", stderr="", returncode=0))
    output = tmp_path / "out"
    with pytest.raises(RuntimeError, match="livekit_server_not_found_on_service_PATH"):
        if probe == "transport":
            qualify_transport.run_parent(output, 1)
        else:
            qualify_rendering.parent(output, ROOT / "src/teleop_v2/loopback.py")
    assert (output / "manifest.json").is_file()


@pytest.mark.parametrize("probe", ["transport", "rendering"])
def test_parent_launches_selected_path(monkeypatch, tmp_path, probe):
    executable = tmp_path / "livekit-server"
    executable.write_text("#!/bin/sh\nexit 1\n")
    executable.chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path))
    monkeypatch.setattr(qualify_transport.importlib.metadata, "version", lambda _name: "test")
    monkeypatch.setattr(qualify_transport, "_free_ports", lambda: [])
    monkeypatch.setattr(qualify_rendering, "_free_ports", lambda: [])
    monkeypatch.setattr(qualify_transport.subprocess, "run", lambda *a, **kw:
                        SimpleNamespace(stdout="", stderr="", returncode=0))
    launched = []
    class LaunchIntercept(Exception):
        pass
    def intercept(argv, **kwargs):
        launched.append(argv)
        raise LaunchIntercept
    monkeypatch.setattr(qualify_transport.subprocess, "Popen", intercept)
    output = tmp_path / "out"
    with pytest.raises(LaunchIntercept):
        if probe == "transport":
            qualify_transport.run_parent(output, 1)
        else:
            qualify_rendering.parent(output, ROOT / "src/teleop_v2/loopback.py")
    assert launched[0][0] == str(executable.resolve())
    from teleop_v2.loopback import resolve_server
    assert resolve_server("livekit-server")["sha256"] == hashlib.sha256(executable.read_bytes()).hexdigest()
