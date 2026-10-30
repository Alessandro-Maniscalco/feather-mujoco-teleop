"""Finite readiness parent around the existing operator-owned service lifetime."""
from pathlib import Path
import json, os, secrets, shutil, subprocess, sys

MAX_SECONDS=1800

def retention_budget(a):
    path=getattr(a,'qualification_retention',None);pin=getattr(a,'qualification_retention_sha256',None)
    if path is None and pin is None:return None
    if path is None or pin is None or not getattr(a,'attended',False) or not getattr(a,'record_qualification',False):raise ValueError('retention_requires_exact_qualification_pair')
    from route_endurance import load_g4_retention,load_moving_retention
    if json.loads(path.read_text()).get('schema') in ('minimal-g4-retention-v2','minimal-g4-rolling-retention-v1','minimal-g4-diagnostic-retention-v1'):
        return load_g4_retention(path,pin,session_seconds=a.seconds)
    return load_moving_retention(path,pin,session_seconds=a.seconds)


def attended_diagnostic_retention_budget(a):
    path=getattr(a,'attended_diagnostic_retention',None)
    pin=getattr(a,'attended_diagnostic_retention_sha256',None)
    if path is None and pin is None:return None
    if path is None or pin is None:raise ValueError('attended_diagnostic_retention_requires_exact_pair')
    if getattr(a,'qualification_retention',None) is not None or getattr(a,'qualification_retention_sha256',None) is not None:
        raise ValueError('attended_and_qualification_retention_are_exclusive')
    from route_endurance import load_attended_diagnostic_retention
    return load_attended_diagnostic_retention(path,pin,attended=getattr(a,'attended',False),
        seconds=getattr(a,'seconds',None),record_qualification=getattr(a,'record_qualification',False))

def attended_diagnostic_retention_identity(a,budget):
    if budget is None:return None
    from route_endurance import attended_diagnostic_storage_bytes
    return dict(path=str(a.attended_diagnostic_retention.resolve()),
        sha256=a.attended_diagnostic_retention_sha256,schema=budget['schema'],
        session_seconds=budget['session_seconds'],
        declared_cap_bytes=attended_diagnostic_storage_bytes(budget),
        reserve_bytes=budget['reserve_bytes'],safety_bytes=budget['safety_bytes'])


def qualification_arguments(a):
    args=[]
    if getattr(a,'latency_profile','local-v1')!='local-v1':args+=['--latency-profile',a.latency_profile]
    if getattr(a,'record_qualification',False):args+=['--record-qualification','--course',str(a.course.resolve())]
    if getattr(a,'owner_cpu',None)is not None:args+=['--owner-cpu',str(a.owner_cpu)]
    if getattr(a,'configuration',None)is not None:args+=['--configuration',str(a.configuration.resolve())]
    if getattr(a,'owner_profile',None)is not None:args+=['--owner-profile',str(a.owner_profile.resolve())]
    if getattr(a,'feedback_plan',None)is not None:args+=['--feedback-plan',str(a.feedback_plan.resolve()),'--feedback-plan-sha256',a.feedback_plan_sha256]
    if getattr(a,'qualification_retention',None)is not None:args+=['--qualification-retention',str(a.qualification_retention.resolve()),'--qualification-retention-sha256',a.qualification_retention_sha256]
    if getattr(a,'attended_diagnostic_retention',None)is not None:args+=['--attended-diagnostic-retention',str(a.attended_diagnostic_retention.resolve()),'--attended-diagnostic-retention-sha256',a.attended_diagnostic_retention_sha256]
    return args

def owner_arguments(a,candidate,entry):
    return [sys.executable,'-B',str(entry),'--owner','--attended',
        '--candidate',str(candidate),'--output',str(a.output.resolve()),'--seconds',str(a.seconds)]+qualification_arguments(a)

def parent_command(a,candidate,entry,unit):
    command=['systemd-run','--user','--wait','--collect','--unit='+unit,
        '--property=Type=exec','--property=Restart=no','--property=KillMode=control-group',
        '--property=RuntimeMaxSec='+str(a.seconds+45)+'s','--property=TimeoutStopSec=10s']
    for name in ('PATH','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','MUJOCO_GL'):
        if name in os.environ:command.append('--setenv='+name+'='+os.environ[name])
    return command+[
        sys.executable,'-B',str(entry),'--attended','--parent-unit',unit,
        '--candidate',str(candidate),'--output',str(a.output.resolve()),'--seconds',str(a.seconds)]+qualification_arguments(a)

def launch_storage_preflight(a):
    parent=Path(a.output).resolve().parent
    budget=getattr(a,'retention_budget',None)
    diagnostic_selected=(getattr(a,'attended_diagnostic_retention',None) is not None
        or getattr(a,'attended_diagnostic_retention_sha256',None) is not None)
    if diagnostic_selected:
        if budget is None:budget=attended_diagnostic_retention_budget(a)
        from route_endurance import storage_preflight,attended_diagnostic_storage_bytes
        storage_preflight(parent,attended_diagnostic_storage_bytes(budget))
    elif budget is not None:
        from route_endurance import storage_preflight,moving_storage_bytes,g4_storage_bytes
        storage_preflight(parent,g4_storage_bytes(budget)if budget.get('schema') in ('minimal-g4-retention-v2','minimal-g4-rolling-retention-v1','minimal-g4-diagnostic-retention-v1')else moving_storage_bytes(budget))
    else:
        from route_endurance import RESERVE_BYTES,existing_storage_path
        free=shutil.disk_usage(existing_storage_path(parent)).free
        if free<RESERVE_BYTES+64*1024**2:raise RuntimeError('attended_requires_8GiB_reserve_and_64MiB_headroom')
    return budget

def launch(a,candidate,entry):
    budget=getattr(a,'retention_budget',None)
    if budget is None and (getattr(a,'qualification_retention',None)is not None or getattr(a,'qualification_retention_sha256',None)is not None):
        budget=retention_budget(a);a.retention_budget=budget
    maximum=7350 if budget is not None and budget.get('schema') in ('minimal-g4-retention-v2','minimal-g4-rolling-retention-v1','minimal-g4-diagnostic-retention-v1')else MAX_SECONDS
    if not 10<=a.seconds<=maximum:raise ValueError('finite_attended_10_to_1800_or_exact_g4')
    budget=launch_storage_preflight(a)
    if a.parent_unit:
        from teleop_v2.lifetime import operator_service_command,private_root
        out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
        command=operator_service_command(owner_arguments(a,candidate,entry),out,parent_unit=a.parent_unit)
        result=subprocess.run(command,check=False)
        identity=json.loads((out/'service-command.json').read_text())
        cleanup=json.loads((out/'manager-cleanup.json').read_text()) if (out/'manager-cleanup.json').exists() else None
        receipt=dict(invoker_exit_code=result.returncode,scope_id=identity['scope_id'],parent_unit=a.parent_unit,
            manager_cleanup=cleanup,private_directory_absent=not private_root(identity['scope_id']).exists(),
            finite_parent_seconds=a.seconds+45,motion_authority='Original input freshness only; lifetime grants none.')
        (out/'launch-result.json').write_text(json.dumps(receipt,indent=2)+'\n')
        return result.returncode or (0 if cleanup and cleanup['shared_cleanup_complete'] and receipt['private_directory_absent'] else 1)
    parent=a.output.resolve().parent
    parent.mkdir(parents=True,exist_ok=True)
    unit='teleop-v2-operator-parent-'+secrets.token_hex(16)+'.service'
    try:return subprocess.run(parent_command(a,candidate,entry,unit),check=False).returncode
    except KeyboardInterrupt:
        subprocess.run(['systemctl','--user','stop',unit],timeout=20,check=False)
        return 130
