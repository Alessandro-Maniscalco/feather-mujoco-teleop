"""Production owned-leader exit-flag qualification, separate from archive tests."""
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import signal
import time
from types import SimpleNamespace

import pytest

from teleop_v2 import worker_liveness as module
from teleop_v2.worker_liveness import OwnedLeader, PF_EXITING, _parse_stat

# Exact raw records from four sealed actual R+PF_EXITING observations;
# provenance is retained inline so isolated checkouts need no external fixture.
ACTUAL_EXIT_ROWS=json.loads(r'''[
  {
    "source": "qualification/evidence/structure-timing-20261017/pf-exiting-trial1/1-openblas1/planner-idle/pf-exiting-observations.json",
    "source_sha256": "917cbff7e3bffd7a5d76e6bc08ca7fbff9ad7387607f4f6c9ea927528f86c38f",
    "identity": [
      1593570,
      1593533,
      161908747
    ],
    "raw_hex": "313539333537302028707974686f6e2920522031353933353333203135393335333320313539333533332030202d312034313935333430203232383537392031303933203020302032373620333720302030203230203020312030203136313930383734372031363236383631353638203234343936332031383434363734343037333730393535313631352034333235333736203733353232353320313430373236303435313337343038203134303732363034353133353938342031323734353532363532313334303720302030203136373831333132203220302030203020313720313220302030203020302030203130363533313238203132323136343438203233313337303735322031343037323630343531343132383620313430373236303435313431353235203134303732363034353134313532352031343037323630343531343239303920390a",
    "raw_sha256": "3240c673edf8c6f3f4d3b2f61aa848d19806d66dd64af804c2ae58e06ae359b5",
    "control_pidfd_ready_after_read": false
  },
  {
    "source": "qualification/evidence/structure-timing-20261017/pf-exiting-trial1/1-openblas1/planner-worked/pf-exiting-observations.json",
    "source_sha256": "1e4f4a699b6951e7e159792cce43d8eef25cd006f899e0d68ab713acca022440",
    "identity": [
      1593600,
      1593533,
      161908908
    ],
    "raw_hex": "313539333630302028707974686f6e2920522031353933353333203135393335333320313539333533332030202d312034313935333430203232373937332031303936203020302032363320333720302030203230203020312030203136313930383930382030203020313834343637343430373337303935353136313520302030203020302030203020302031363738313331322032203020302030203137203620302030203020302030203020302030203020302030203020390a",
    "raw_sha256": "2a21de438663262f4831bee05535c16de4be9cccd282c3fee04ca15e0c92942d",
    "control_pidfd_ready_after_read": false
  },
  {
    "source": "qualification/evidence/structure-timing-20261017/pf-exiting-trial1/2-openblas1/planner-idle/pf-exiting-observations.json",
    "source_sha256": "98f36af19e79c215bcadc7c5e0842e340d243b8b6d3242146e42477e528e62ba",
    "identity": [
      1593687,
      1593657,
      161909203
    ],
    "raw_hex": "313539333638372028707974686f6e2920522031353933363537203135393336353720313539333635372030202d31203431393533343020323235373137203130393720302030203235392033352031203020323020302031203020313631393039323033203020302031383434363734343037333730393535313631352030203020302030203020302030203136373831333132203220302030203020313720313520302030203020302030203020302030203020302030203020390a",
    "raw_sha256": "cc05075d89e0851908ee9ab0b25b569cd309d9dfa993f4378b36d49a8fab4d5d",
    "control_pidfd_ready_after_read": false
  },
  {
    "source": "qualification/evidence/structure-timing-20261017/pf-exiting-trial1/2-openblas1/planner-worked/pf-exiting-observations.json",
    "source_sha256": "9ad90b52d1352b054efebd9e73b9a27366ace223195670b9ce3e57e9863afbe1",
    "identity": [
      1593727,
      1593657,
      161909368
    ],
    "raw_hex": "313539333732372028707974686f6e2920522031353933363537203135393336353720313539333635372030202d312034313935333430203232393537392031303938203020302032363220333620302030203230203020312030203136313930393336382030203020313834343637343430373337303935353136313520302030203020302030203020302031363738313331322032203020302030203137203420302030203020302030203020302030203020302030203020390a",
    "raw_sha256": "0ed861840918f159f3d0812f4e89623e14fa61edce7d7016ba6809414b722f20",
    "control_pidfd_ready_after_read": false
  }
]''')


def stat(*,pid=b'123',parent=b'42',start=b'987',flags=b'0',state=b'S',comm=b'owned ) ( name'):
    fields=[b'0']*50
    fields[0]=state;fields[1]=parent;fields[6]=flags;fields[19]=start
    return pid+b' ('+comm+b') '+b' '.join(fields)+b'\n'


def from_raw(monkeypatch,raw,identity=(123,42,987)):
    guard=OwnedLeader.__new__(OwnedLeader);guard.fd=12345;guard.closed=False;guard.identity=identity
    def pread(fd,size,offset):
        assert (fd,size,offset)==(12345,4097,0)
        return raw
    monkeypatch.setattr(module.os,'pread',pread)
    return guard


@pytest.mark.parametrize('state',list('RSDTtKWPI'))
def test_known_live_states_and_exit_flag_are_independent(monkeypatch,state):
    assert from_raw(monkeypatch,stat(state=state.encode())).available()
    assert not from_raw(monkeypatch,stat(state=state.encode(),flags=b'4')).available()


@pytest.mark.parametrize('state',list('ZXx?'))
def test_dead_or_unknown_state_refuses_even_without_flag(monkeypatch,state):
    assert not from_raw(monkeypatch,stat(state=state.encode())).available()


@pytest.mark.parametrize('flags',[b'-1',b'+4',b'0x4',b'4x',b'',b'18446744073709551616',b'0'*21,b'\xff',b'\x00'])
def test_flags_must_be_bounded_unsigned_decimal(monkeypatch,flags):
    assert not from_raw(monkeypatch,stat(flags=flags)).available()


@pytest.mark.parametrize('field,value',[('pid',b'124'),('parent',b'43'),('start',b'988'),
                                      ('pid',b'0'),('pid',b'2147483648'),('parent',b'2147483648'),
                                      ('pid',b'-123'),('parent',b'-42'),('start',b'-987'),
                                      ('start',b'18446744073709551616')])
def test_exact_preopened_identity_and_integer_bounds(monkeypatch,field,value):
    assert not from_raw(monkeypatch,stat(**{field:value})).available()


@pytest.mark.parametrize('raw',[None,b'',b'x'*4097,stat()[:-1],stat().replace(b' (',b' [',1),
                                b'] '.join(stat().rsplit(b') ',1)),stat()+b'0\n',
                                b'123 (comm) S 42 0 0 0 0 0\n'])
def test_missing_truncated_or_malformed_record_fails_closed(monkeypatch,raw):
    assert not from_raw(monkeypatch,raw).available()


def test_missing_flag_field_and_overwide_complete_record(monkeypatch):
    raw=stat();prefix,body=raw.rsplit(b') ',1);fields=body.split();del fields[6]
    assert not from_raw(monkeypatch,prefix+b') '+b' '.join(fields)+b'\n').available()
    # A trailing newline alone cannot make a short/truncated record valid.
    assert not from_raw(monkeypatch,prefix+b') '+b' '.join(fields[:20])+b'\n').available()
    assert not from_raw(monkeypatch,stat(comm=b'a'*4096)).available()


def test_large_legal_flags_and_arbitrary_comm_keep_exact_binding(monkeypatch):
    value=((1<<64)-1)&~PF_EXITING
    raw=stat(flags=str(value).encode(),comm=b'a\n) tricky ( ) \xff')
    assert _parse_stat(raw)==(123,'S',42,987,value)
    assert from_raw(monkeypatch,raw).available()


def test_actual_recorded_running_exiting_leaders_are_refused_before_group_death(monkeypatch):
    assert len(ACTUAL_EXIT_ROWS)==4
    for row in ACTUAL_EXIT_ROWS:
        assert row['control_pidfd_ready_after_read'] is False
        raw=bytes.fromhex(row['raw_hex']);identity=tuple(row['identity'])
        assert hashlib.sha256(raw).hexdigest()==row['raw_sha256']
        assert _parse_stat(raw)[1]=='R' and _parse_stat(raw)[4]&PF_EXITING
        assert not from_raw(monkeypatch,raw,identity).available()



def test_exact_host_kernel_evidence_validates():
    module._validate_kernel()


@pytest.mark.parametrize('which',('release','signature','header_hash','header_definition','missing_header','oversize_header'))
def test_unknown_host_or_missing_mutated_evidence_refuses_before_proc_open(monkeypatch,tmp_path,which):
    fake=SimpleNamespace(_parent_pid=os.getpid(),pid=os.getpid(),is_alive=lambda:True)
    opened=[]
    monkeypatch.setattr(module.os,'open',lambda *args,**kwargs:opened.append(args))
    if which=='release':monkeypatch.setattr(module.os,'uname',lambda:SimpleNamespace(release='unqualified-kernel'))
    elif which=='signature':monkeypatch.setattr(module,'_KERNEL_SIGNATURE',b'wrong\n')
    else:
        header=tmp_path/'sched.h';monkeypatch.setattr(module,'_KERNEL_HEADER',header)
        if which=='header_hash':header.write_bytes(b'#define PF_EXITING 0x4\n')
        elif which=='header_definition':
            body=b'#define PF_EXITING 0x8\n';header.write_bytes(body)
            monkeypatch.setattr(module,'_HEADER_SHA256',hashlib.sha256(body).hexdigest())
        elif which=='oversize_header':header.write_bytes(b'x'*131073)
    with pytest.raises(RuntimeError,match='unsupported_worker_liveness_kernel'):OwnedLeader(fake)
    assert not opened


def idle(ready):
    ready.set()
    while True:time.sleep(.01)


def until(predicate):
    end=time.monotonic()+3
    while time.monotonic()<end:
        if predicate():return
        time.sleep(.001)
    assert predicate()


def test_actual_owned_stop_continue_reap_preopened_fd_and_startup_only_validation(monkeypatch):
    context=mp.get_context('spawn');ready=context.Event();process=context.Process(target=idle,args=(ready,))
    process.start();guard=None;pidfd=None
    try:
        assert ready.wait(3);guard=OwnedLeader(process);identity=guard.identity
        assert identity[0]==process.pid and identity[1]==os.getpid()
        fd=guard.fd;pidfd=os.pidfd_open(process.pid)
        info=dict(line.split(':',1) for line in Path(f'/proc/self/fdinfo/{pidfd}').read_text().splitlines())
        assert int(info['Pid'])==identity[0]
        def unexpected_validation():raise AssertionError('kernel validation on hot path')
        monkeypatch.setattr(module,'_validate_kernel',unexpected_validation)
        for _ in range(10):assert guard.available()
        signal.pidfd_send_signal(pidfd,signal.SIGSTOP)
        until(lambda:guard.read()[1]=='T')
        for _ in range(10):assert guard.available() and guard.identity==identity and guard.fd==fd
        signal.pidfd_send_signal(pidfd,signal.SIGCONT)
        until(lambda:guard.read()[1] not in ('T','t'))
        for _ in range(10):assert guard.available()
        signal.pidfd_send_signal(pidfd,signal.SIGKILL);process.join(3)
        assert process.exitcode==-9 and not guard.available()
        guard.close();guard.close();assert not guard.available()
        with pytest.raises(OSError):os.fstat(fd)
    finally:
        if process.is_alive():process.kill();process.join(3)
        if guard is not None:guard.close()
        if pidfd is not None:os.close(pidfd)


def test_initial_flagged_identity_closes_preopened_fd(monkeypatch):
    fake=SimpleNamespace(_parent_pid=os.getpid(),pid=123,is_alive=lambda:True)
    monkeypatch.setattr(module,'_validate_kernel',lambda:None)
    monkeypatch.setattr(module.os,'open',lambda *args:777)
    monkeypatch.setattr(module.os,'pread',lambda *args:stat(parent=str(os.getpid()).encode(),flags=b'4'))
    closed=[];monkeypatch.setattr(module.os,'close',closed.append)
    with pytest.raises(ValueError,match='owned_leader_identity_mismatch'):OwnedLeader(fake)
    assert closed==[777]
