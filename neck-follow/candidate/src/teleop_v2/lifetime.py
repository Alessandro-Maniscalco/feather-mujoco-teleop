"""Explicit managed runtime lifetime, separate from actuator authority.

The supported whole-owner boundary is a fresh transient user service. systemd
owns the cgroup and reaping; ExecStopPost removes only this run's random names.
Ordinary unit-test constructors remain usable without claiming this boundary.
"""
from __future__ import annotations
import argparse
import atexit
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import re
import secrets
import signal
import stat
import subprocess
import sys
import tempfile
import time
import threading

TOKEN=re.compile(r'[0-9a-f]{32}\Z')
ENV='TELEOP_V2_LIFETIME_TOKEN'
MAX_CHILDREN=64
MAX_NAMES=512
_current=None


def _token(value):
    if type(value) is not str or TOKEN.fullmatch(value) is None:
        raise ValueError('exact random lifetime token required')
    return value


def unit_name(token):return 'teleop-v2-owner-'+_token(token)+'.service'


def private_root(token):return Path('/run/user')/str(os.getuid())/('teleop-v2-owner-'+_token(token))


def shared_prefix(token):return 'tv2_'+_token(token)+'_'


def _cgroup(pid):
    rows=(Path('/proc')/str(pid)/'cgroup').read_text().splitlines()
    matches=[row[3:] for row in rows if row.startswith('0::')]
    if len(matches)!=1:raise RuntimeError('unified cgroup required')
    return matches[0]


def _membership(token,pid):
    group=_cgroup(pid)
    if Path(group).name!=unit_name(token):
        raise RuntimeError('process outside declared lifetime cgroup')
    return group


def _write_once(directory,name,value):
    """Anchor writes in an existing owned directory, without following links."""
    data=json.dumps(value,sort_keys=True,allow_nan=False,indent=2).encode()+b'\n'
    if len(data)>65536:raise ValueError('bounded lifetime receipt exceeded')
    descriptor=os.open(directory,os.O_RDONLY|os.O_DIRECTORY|os.O_NOFOLLOW)
    temporary=name+'.pending'
    try:
        fd=os.open(temporary,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600,dir_fd=descriptor)
        try:
            with os.fdopen(fd,'wb') as stream:stream.write(data);stream.flush();os.fsync(stream.fileno())
            # A lifecycle receipt is append-only by name, including failed runs.
            try:os.stat(name,dir_fd=descriptor,follow_symlinks=False)
            except FileNotFoundError:pass
            else:raise FileExistsError(name)
            os.rename(temporary,name,src_dir_fd=descriptor,dst_dir_fd=descriptor)
            os.fsync(descriptor)
        except BaseException:
            try:os.unlink(temporary,dir_fd=descriptor)
            except FileNotFoundError:pass
            raise
    finally:os.close(descriptor)


class OwnerLifetime:
    """Adopt the exact service scope before constructing any IPC or child."""
    def __init__(self,output=None):
        global _current
        if _current is not None:raise RuntimeError('lifetime already adopted')
        token=_token(os.environ.get(ENV))
        expected=int(os.environ.get('TELEOP_V2_LIFETIME_OWNER_PID','0'))
        if expected!=os.getpid():raise RuntimeError('actuator owner identity mismatch')
        if mp.current_process().name!='MainProcess':raise RuntimeError('only main owner adopts scope')
        self.cgroup=_membership(token,os.getpid())
        self.token=token
        self.output=Path(os.environ['TELEOP_V2_LIFETIME_OUTPUT'])
        if output is not None and Path(output).resolve()!=self.output.resolve():
            raise RuntimeError('lifetime output mismatch')
        self.private_root=private_root(token)
        directory=self.private_root.lstat()
        if not stat.S_ISDIR(directory.st_mode) or directory.st_uid!=os.getuid() or stat.S_IMODE(directory.st_mode)!=0o700:
            raise RuntimeError('private lifetime directory ownership mismatch')
        self.owner_pid=os.getpid();self.children=[];self.registrations=[];self.closed=False
        self._registration_lock=threading.Lock()
        # SemLock generates names from this inherited multiprocessing config.
        # Set it before Queue/Lock allocation, not after registering a child.
        mp.current_process()._config['semprefix']='/'+shared_prefix(token)+'sem'
        _current=self
        atexit.register(self.close)

    def register(self,process,role):
        # Independent background spawners share the existing finite capacity.
        with self._registration_lock:
            if self.closed or os.getpid()!=self.owner_pid:raise RuntimeError('closed/non-owner lifetime')
            if len(self.children)>=MAX_CHILDREN:raise RuntimeError('finite owned child limit')
            if type(role) is not str or not re.fullmatch(r'[a-z0-9_-]{1,48}',role):raise ValueError('bounded child role')
            pid=process.pid
            if type(pid) is not int or pid<=1:raise ValueError('started owned process required')
            fields=(Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
            if int(fields[1])!=self.owner_pid:raise RuntimeError('child is not direct owner descendant')
            descriptor=os.pidfd_open(pid)
            try:
                try:
                    if _membership(self.token,pid)!=self.cgroup:raise RuntimeError('child cgroup changed')
                except BaseException:
                    signal.pidfd_send_signal(descriptor,signal.SIGKILL)
                    raise
            finally:os.close(descriptor)
            tid=threading.get_native_id()
            spawning=(Path('/proc/self/task')/str(tid)/'stat').read_text().rsplit(')',1)[1].split()
            self.registrations.append(dict(pid=pid,role=role,start_ticks=int(fields[19]),
                spawner_tid=tid,spawner_start_ticks=int(spawning[19]),registered_ns=time.monotonic_ns()))
            self.children.append((role,process))

    def close(self):
        with self._registration_lock:
            if self.closed:return {'already_closed':True}
            self.closed=True
            children=[]
            for role,process in self.children:
                code=process.poll() if isinstance(process,subprocess.Popen) else process.exitcode
                children.append({'role':role,'pid':process.pid,'exit_code':code,'alive':code is None})
            receipt={'scope_id':self.token,'owner_pid':self.owner_pid,'at_ns':time.monotonic_ns(),
                'registered_children':children,'all_registered_children_exited':all(not c['alive'] for c in children),
                'final_resource_cleanup':'pending user-manager ExecStopPost after main process exit'}
            _write_once(self.output,'owner-close.json',receipt)
            return receipt

def ensure_owned_scope():
    if sys.platform == 'darwin':
        from .macos_preview import owned_scope
        return owned_scope()
    if ENV not in os.environ:return None
    if _current is not None:
        if _current.closed:raise RuntimeError('lifetime closed')
        return _current
    # Spawned workers inherit the namespace but are not the actuator owner.
    if os.environ.get('TELEOP_V2_LIFETIME_OWNER_PID')!=str(os.getpid()):
        _membership(_token(os.environ[ENV]),os.getpid())
        return None
    return OwnerLifetime()


def register_owned_child(process,role):
    scope=ensure_owned_scope()
    if scope is not None:scope.register(process,role)


def shared_memory_name():
    ensure_owned_scope()
    if ENV not in os.environ:return None
    return shared_prefix(os.environ[ENV])+'shm_'+secrets.token_hex(8)


def temporary_directory(prefix):
    scope=ensure_owned_scope()
    if scope is None:return tempfile.TemporaryDirectory(prefix=prefix)
    if not re.fullmatch(r'[a-z0-9-]{1,48}',prefix):raise ValueError('bounded private directory prefix')
    return tempfile.TemporaryDirectory(prefix=prefix,dir=scope.private_root)


def cleanup_scope(token,output):
    """Called by ExecStopPost after the managed main and its children stop."""
    _membership(token,os.getpid())
    prefix=shared_prefix(token)
    names=[];errors=[];matched=0
    # A 128-bit private prefix is allocated before any resource exists. It
    # covers death between resource allocation and owner registration.
    for path in Path('/dev/shm').iterdir():
        if not (path.name.startswith(prefix) or path.name.startswith('sem.'+prefix)):continue
        matched+=1
        if matched>MAX_NAMES:
            errors.append('shared_name_limit');break
        entry=path.lstat()
        if not stat.S_ISREG(entry.st_mode) or entry.st_uid!=os.getuid():
            errors.append('unexpected_scoped_entry_type');continue
        try:path.unlink();names.append(path.name)
        except FileNotFoundError:pass
    # RuntimeDirectory is created/removed by the manager, including a kill
    # before the Python owner executes its first instruction. This helper
    # never recursively deletes a caller-selected directory.
    receipt={'scope_id':token,'at_ns':time.monotonic_ns(),'post_pid':os.getpid(),
        'service_result':os.environ.get('SERVICE_RESULT'),'exit_code':os.environ.get('EXIT_CODE'),
        'exit_status':os.environ.get('EXIT_STATUS'),
        'private_directory_cleanup':'systemd RuntimeDirectory removal after ExecStopPost',
        'private_directory':str(private_root(token)),
        'removed_shared_names':names,'errors':errors,'shared_cleanup_complete':not errors,
        'reaper':'systemd user manager; no fixture reaping'}
    _write_once(output,'manager-cleanup.json',receipt)
    return receipt


def service_command(command,output,*,max_runtime_s=120,token=None,network_preview=False):
    """Return one concrete transient-service command; never writes a unit file."""
    maximum=1830 if network_preview else 180
    if type(max_runtime_s) is not int or not 1<=max_runtime_s<=maximum:raise ValueError(f'finite service lifetime 1..{maximum}s')
    return _service_command(command,output,max_runtime_s=max_runtime_s,token=token)


def operator_service_command(command,output,*,parent_unit='teleop-quest-ready.service',token=None):
    """Operator lifetime belongs to its readiness service, not a trial timer.

    This grants NO motion authority. Original input expiry and finite
    certified reference/brake budgets remain executor-local requirements.
    Only a caller already inside the exact parent cgroup may request it.
    """
    if (parent_unit!='teleop-quest-ready.service' and
            not re.fullmatch(r'teleop-v2-operator-parent-[0-9a-f]{32}\.service',parent_unit)):
        raise ValueError('exact_owned_operator_parent_required')
    if Path(_cgroup(os.getpid())).name!=parent_unit:
        raise RuntimeError('operator_launcher_outside_readiness_parent')
    return _service_command(command,output,max_runtime_s=None,token=token,parent_unit=parent_unit)


def _service_command(command,output,*,max_runtime_s,token,parent_unit=None):
    if (not command or len(command)>64 or not os.path.isabs(command[0]) or
            any(type(c) is not str or '\0' in c for c in command) or
            sum(len(c.encode()) for c in command)>16384):
        raise ValueError('absolute trusted command required')
    token=_token(token or secrets.token_hex(16));output=Path(output)
    if not output.is_dir() or output.is_symlink():raise ValueError('existing owned receipt directory required')
    output=output.resolve()
    helper=Path(__file__).resolve()
    # These ExecStopPost arguments are fixed trusted paths/hex, never wire.
    # Reject systemd specifier/expansion syntax rather than quote ambiguously.
    if any(not re.fullmatch(r'[/A-Za-z0-9_.-]+',s) for s in (sys.executable,str(helper),str(output))):
        raise ValueError('lifetime helper paths require unambiguous systemd syntax')
    stop=f'{sys.executable} {helper} --cleanup --token {token} --output {output}'
    result=['systemd-run','--user','--wait','--collect','--unit='+unit_name(token),
        '--property=Type=exec','--property=ExitType=main','--property=Restart=no',
        '--property=KillMode=control-group','--property=SendSIGKILL=yes','--property=Delegate=no',
        '--property=RuntimeDirectory=teleop-v2-owner-'+token,'--property=RuntimeDirectoryMode=0700',
        '--property=RuntimeDirectoryPreserve=no',
        '--property=TimeoutStartSec=15s','--property=TimeoutStopSec=2s',
        '--property=RuntimeMaxSec='+('infinity' if parent_unit else str(max_runtime_s)+'s'),'--property=ExecStopPost='+stop,
        '--property=WorkingDirectory='+str(Path.cwd()),
        '--property=StandardOutput=append:'+str(output/'service.stdout'),
        '--property=StandardError=append:'+str(output/'service.stderr')]
    if parent_unit:
        result += ['--property=BindsTo='+parent_unit,'--property=PartOf='+parent_unit,
                   '--property=After='+parent_unit]
    # systemd does not inherit the caller's PYTHONPATH. Bind fresh services to
    # this helper's candidate; otherwise an old editable installation can
    # silently provide a different lifetime/IPC implementation after exec.
    result += ['--setenv=PYTHONPATH='+str(helper.parents[1]),
               '--setenv=PYTHONDONTWRITEBYTECODE=1']
    for name in ('PATH','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','MUJOCO_GL'):
        if name in os.environ:result.append('--setenv='+name+'='+os.environ[name])
    result += [sys.executable,str(helper),'--exec-owner','--token',token,'--output',str(output),'--',*command]
    _write_once(output,'service-command.json',{'scope_id':token,'unit':unit_name(token),'command':result,
        'helper_sha256':hashlib.sha256(helper.read_bytes()).hexdigest(),'max_runtime_s':max_runtime_s,
        **({'lifetime_policy':'operator_parent_bound_v1','parent_unit':parent_unit,
            'motion_authority':'No authority from service lifetime; original input and reference budgets stay finite.'}if parent_unit else {})})
    return result


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--token',required=True)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--cleanup',action='store_true');parser.add_argument('--exec-owner',action='store_true')
    parser.add_argument('command',nargs=argparse.REMAINDER);args=parser.parse_args()
    token=_token(args.token);_membership(token,os.getpid())
    if args.cleanup:
        if args.exec_owner or args.command:parser.error('cleanup has no command')
        return 0 if cleanup_scope(token,args.output)['shared_cleanup_complete'] else 1
    command=args.command[1:] if args.command[:1]==['--'] else args.command
    if not args.exec_owner or not command or not os.path.isabs(command[0]):parser.error('absolute owner command required')
    directory=private_root(token)
    if os.environ.get('RUNTIME_DIRECTORY')!=str(directory) or not directory.is_dir() or directory.is_symlink():
        raise RuntimeError('manager-created private directory required')
    _write_once(args.output,'owner-start.json',{'scope_id':token,'owner_pid':os.getpid(),
        'parent_pid':os.getppid(),'group':os.getpgrp(),'session':os.getsid(0),
        'cgroup':_cgroup(os.getpid()),'private_directory':str(directory),'at_ns':time.monotonic_ns()})
    os.environ.update({ENV:token,'TELEOP_V2_LIFETIME_OWNER_PID':str(os.getpid()),
                       'TELEOP_V2_LIFETIME_OUTPUT':str(args.output.resolve())})
    os.execv(command[0],command)


if __name__=='__main__':raise SystemExit(main())
