"""Real owned kernel lifecycle checks and invalid-policy rejection."""
from pathlib import Path
import json,os,subprocess,sys
import pytest
from teleop_v2.core_scheduling import OwnedCoreCookie,validate,POLICY

ROOT=Path(__file__).resolve().parents[1]


def test_disarmed_proof_is_required_before_any_lifetime_or_child():
    owner=OwnedCoreCookie(2)
    with pytest.raises(RuntimeError,match='disarmed'):owner.prepare(disarmed=False)
    assert owner.process is None and not owner.active and not owner.close()['valid']


@pytest.mark.parametrize('value',[None,True,'unqualified'])
def test_unknown_policy_rejects(value):
    with pytest.raises(ValueError):validate(dict(owner_smt_policy=value))
    assert not validate({})


def test_cookie_requires_existing_bounded_pacing_and_ipc():
    with pytest.raises(ValueError):validate(dict(owner_smt_policy=POLICY))
    assert validate(dict(owner_smt_policy=POLICY,owner_pacing_policy='cpu_reserve_without_catchup_v1',owner_ipc_policy='shared_frames_without_owner_feeders_v1'))


@pytest.mark.parametrize('mode',['ordinary','keeper-death','failed-activation','changed-cookie','wrong-thread'])
def test_owned_cookie_kernel_restoration_and_faults(tmp_path,mode):
    result=tmp_path/'result.json';env=dict(os.environ,PYTHONPATH=str(ROOT/'src'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
    process=subprocess.run([sys.executable,'-B',str(ROOT/'tools/run_owned.py'),'--receipt-dir',str(tmp_path/'lifetime'),'--max-seconds','30','--',sys.executable,'-B',str(ROOT/'qualification/probe_core_cookie.py'),mode,str(result)],
        cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=40)
    assert process.returncode==0,process.stdout.decode(errors='replace')
    report=json.loads(result.read_text());assert report['verdict']=='Pass'and all(report['checks'].values())
    launch=json.loads((tmp_path/'lifetime/launch-result.json').read_text())
    assert launch['manager_cleanup']['shared_cleanup_complete']and launch['private_directory_absent']
