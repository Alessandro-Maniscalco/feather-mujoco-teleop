"""Fail-closed admission for the trusted standalone CLI lifetime guard."""
from pathlib import Path
import os
import subprocess
import sys
import time

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'qualification'))
import analysis_cli_guard as guard


@pytest.mark.parametrize('expected', (1,True,None))
def test_invalid_parent_cannot_open_descriptors(monkeypatch,expected):
    monkeypatch.setattr(guard.os,'pidfd_open',lambda *args:pytest.fail('invalid parent admitted'))
    with pytest.raises(RuntimeError,match='dispatcher parent'):
        guard.install_guard(expected,time.monotonic_ns()+1_000_000_000)


def test_shared_session_or_group_is_rejected_before_pidfd(monkeypatch):
    monkeypatch.setattr(guard.os,'getpid',lambda:456)
    monkeypatch.setattr(guard.os,'getppid',lambda:123)
    monkeypatch.setattr(guard.os,'getsid',lambda _:123)
    monkeypatch.setattr(guard.os,'pidfd_open',lambda *args:pytest.fail('shared session admitted'))
    with pytest.raises(RuntimeError,match='dedicated CLI session'):
        guard.install_guard(123,time.monotonic_ns()+1_000_000_000)


@pytest.mark.parametrize('offset',(-1,181_000_000_000))
def test_real_invalid_deadline_never_executes_command(tmp_path,offset):
    marker=tmp_path/'must-not-exist'
    result=subprocess.run([sys.executable,str(ROOT/'qualification/analysis_cli_guard.py'),
        '--parent-pid',str(os.getpid()),'--deadline-ns',str(time.monotonic_ns()+offset),'--',
        sys.executable,'-c','from pathlib import Path;Path('+repr(str(marker))+').write_text("executed")'],
        start_new_session=True,capture_output=True,timeout=3)
    assert result.returncode!=0 and b'finite remaining attempt deadline' in result.stderr
    assert not marker.exists()


def test_parent_death_during_pidfd_installation_fails_without_fork(monkeypatch):
    parents=iter((123,987));closed=[]
    monkeypatch.setattr(guard.os,'getpid',lambda:456)
    monkeypatch.setattr(guard.os,'getppid',lambda:next(parents))
    monkeypatch.setattr(guard.os,'getsid',lambda _:456)
    monkeypatch.setattr(guard.os,'getpgrp',lambda:456)
    monkeypatch.setattr(guard.os,'pidfd_open',lambda pid:10 if pid==123 else 11)
    monkeypatch.setattr(guard.os,'pipe2',lambda flags:(12,13))
    monkeypatch.setattr(guard.os,'close',closed.append)
    monkeypatch.setattr(guard.os,'fork',lambda:pytest.fail('changed parent admitted'))
    with pytest.raises(RuntimeError,match='dispatcher changed'):
        guard.install_guard(123,time.monotonic_ns()+1_000_000_000)
    assert closed==[10,11,12,13]
