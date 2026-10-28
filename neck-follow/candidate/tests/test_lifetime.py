"""Managed owner death, startup gaps and exact resource cleanup boundaries."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import pytest

from teleop_v2 import lifetime


def wait_for(predicate,seconds=8):
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline:
        value=predicate()
        if value:return value
        time.sleep(.01)
    raise AssertionError('bounded lifecycle observation expired')


def load_when(path):
    if not path.exists():return None
    try:return json.loads(path.read_text())
    except json.JSONDecodeError:return None


@pytest.mark.parametrize('token',('',None,True,'../unsafe','A'*32,'a'*31,'a'*33))
def test_invalid_scope_cannot_allocate_names(token):
    with pytest.raises(ValueError):lifetime.shared_prefix(token)


@pytest.mark.parametrize('maximum',(True,0,181))
def test_invalid_service_bound_does_not_launch(tmp_path,maximum):
    with pytest.raises(ValueError,match='finite service'):
        lifetime.service_command([sys.executable,'-V'],tmp_path,max_runtime_s=maximum)
    assert not list(tmp_path.iterdir())


def test_symlink_receipt_directory_rejected_before_resolve(tmp_path):
    actual=tmp_path/'actual';actual.mkdir();link=tmp_path/'link';link.symlink_to(actual,target_is_directory=True)
    with pytest.raises(ValueError,match='owned receipt directory'):
        lifetime.service_command([sys.executable,'-V'],link)
    assert not list(actual.iterdir())


def test_declared_scope_outside_service_rejected_before_ipc(tmp_path,monkeypatch):
    monkeypatch.setenv(lifetime.ENV,uuid.uuid4().hex)
    monkeypatch.setenv('TELEOP_V2_LIFETIME_OWNER_PID',str(os.getpid()))
    monkeypatch.setenv('TELEOP_V2_LIFETIME_OUTPUT',str(tmp_path))
    with pytest.raises(RuntimeError,match='outside declared lifetime cgroup'):
        lifetime.shared_memory_name()
    assert not list(tmp_path.iterdir())


def test_cleanup_never_follows_scoped_symlink_or_removes_foreign_name(tmp_path,monkeypatch):
    token=uuid.uuid4().hex;prefix=lifetime.shared_prefix(token)
    regular=Path('/dev/shm')/(prefix+'owned');link=Path('/dev/shm')/(prefix+'link')
    unrelated=Path('/dev/shm')/('test_other_'+uuid.uuid4().hex)
    target=tmp_path/'outside';target.write_text('must remain')
    regular.write_bytes(b'owned');link.symlink_to(target);unrelated.write_bytes(b'other')
    monkeypatch.setattr(lifetime,'_membership',lambda *_:'test-only')
    try:
        receipt=lifetime.cleanup_scope(token,tmp_path)
        assert not regular.exists() and link.is_symlink()
        assert target.read_text()=='must remain' and unrelated.read_bytes()==b'other'
        assert not receipt['shared_cleanup_complete']
        assert receipt['errors']==['unexpected_scoped_entry_type']
    finally:
        for path in (regular,link,unrelated):
            try:path.unlink()
            except FileNotFoundError:pass


def test_real_managed_owner_death_reaps_stopped_child_and_scoped_ipc(tmp_path):
    script=tmp_path/'owner.py'
    script.write_text('''
import json,os,subprocess,sys,time
from pathlib import Path
from teleop_v2.lifetime import ensure_owned_scope,register_owned_child,temporary_directory
from teleop_v2.shared_slot import LatestSharedSlot
from teleop_v2.atomic_queue import AtomicPipeQueue
s=ensure_owned_scope();slot=LatestSharedSlot(1024);queue=AtomicPipeQueue(1)
private=temporary_directory('fixture-');Path(private.name,'dummy').write_text('synthetic')
child=subprocess.Popen([sys.executable,'-c','import time;time.sleep(60)'],start_new_session=True)
register_owned_child(child,'sleeping-child')
Path(sys.argv[1],'ready.json').write_text(json.dumps({'owner':os.getpid(),'child':child.pid,'slot':slot._memory.name,'private':private.name,'scope':str(s.private_root)}))
while True:time.sleep(.01)
''')
    command=lifetime.service_command([sys.executable,str(script),str(tmp_path)],tmp_path,max_runtime_s=15)
    invoker=subprocess.Popen(command,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
    identity=json.loads((tmp_path/'service-command.json').read_text());ready=None
    try:
        ready=wait_for(lambda:load_when(tmp_path/'ready.json'))
        assert ready['slot'].startswith(lifetime.shared_prefix(identity['scope_id']))
        # A new POSIX session is still inside the exact service cgroup.
        assert os.getsid(ready['child'])==ready['child']!=ready['owner']
        for pid,sig in ((ready['child'],signal.SIGSTOP),(ready['owner'],signal.SIGKILL)):
            fd=os.pidfd_open(pid)
            try:signal.pidfd_send_signal(fd,sig)
            finally:os.close(fd)
        invoker.wait(timeout=8)
        cleanup=json.loads((tmp_path/'manager-cleanup.json').read_text())
        assert cleanup['shared_cleanup_complete']
        assert not Path('/proc',str(ready['owner'])).exists()
        assert not Path('/proc',str(ready['child'])).exists()
        assert not Path('/dev/shm',ready['slot']).exists()
        assert not Path(ready['scope']).exists()
        assert not any(p.name.startswith((lifetime.shared_prefix(identity['scope_id']),
            'sem.'+lifetime.shared_prefix(identity['scope_id']))) for p in Path('/dev/shm').iterdir())
    finally:
        if invoker.poll() is None:
            subprocess.run(['systemctl','--user','stop',identity['unit']],capture_output=True,timeout=5)
            invoker.wait(timeout=3)


def test_real_startup_death_before_python_scope_adoption(tmp_path):
    command=lifetime.service_command([sys.executable,'-c','import time;time.sleep(60)'],tmp_path,max_runtime_s=15)
    invoker=subprocess.Popen(command,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
    identity=json.loads((tmp_path/'service-command.json').read_text())
    try:
        started=wait_for(lambda:load_when(tmp_path/'owner-start.json'))
        assert started['owner_pid']!=invoker.pid
        fd=os.pidfd_open(started['owner_pid'])
        try:signal.pidfd_send_signal(fd,signal.SIGKILL)
        finally:os.close(fd)
        invoker.wait(timeout=8)
        assert not Path('/proc',str(started['owner_pid'])).exists()
        assert not lifetime.private_root(identity['scope_id']).exists()
        assert json.loads((tmp_path/'manager-cleanup.json').read_text())['shared_cleanup_complete']
    finally:
        if invoker.poll() is None:
            subprocess.run(['systemctl','--user','stop',identity['unit']],capture_output=True,timeout=5)
            invoker.wait(timeout=3)


def test_real_normal_close_has_separate_owner_and_manager_receipts(tmp_path):
    code='from teleop_v2.lifetime import ensure_owned_scope;from teleop_v2.shared_slot import LatestSharedSlot;s=ensure_owned_scope();v=LatestSharedSlot(100);v.close();s.close()'
    command=lifetime.service_command([sys.executable,'-c',code],tmp_path,max_runtime_s=15)
    result=subprocess.run(command,capture_output=True,timeout=8)
    assert result.returncode==0,result.stderr.decode()
    owner=json.loads((tmp_path/'owner-close.json').read_text())
    manager=json.loads((tmp_path/'manager-cleanup.json').read_text())
    assert owner['all_registered_children_exited']
    assert manager['shared_cleanup_complete'] and not manager['removed_shared_names']
    assert not lifetime.private_root(owner['scope_id']).exists()
