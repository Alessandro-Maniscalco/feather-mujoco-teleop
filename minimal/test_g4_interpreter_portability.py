"""Offline interpreter-selection checks; no G4 owner or service is launched."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import g4_runner as runner
import moving_endurance


def test_runner_python_rejects_nonabsolute_missing_or_nonexecutable(tmp_path,monkeypatch):
    nonexec=tmp_path/'nonexec';nonexec.write_text('not executable')
    for value in ('','python',str(tmp_path/'missing'),str(nonexec)):
        with monkeypatch.context() as m:
            m.setattr(sys,'executable',value)
            with pytest.raises(ValueError,match='runner_python_executable_required'):
                runner.runner_python()


def test_prepare_and_run_bind_selected_python_without_candidate_venv(tmp_path,monkeypatch):
    candidate=tmp_path/'candidate';wire=candidate/'operator/camera/control-wire.mjs'
    wire.parent.mkdir(parents=True);wire.write_text('wire')
    node=tmp_path/'node';node.write_text('node');node.chmod(0o755)
    vendor=tmp_path/'vendor';vendor.mkdir()
    for name in ('three.module.js','three.core.js'):(vendor/name).write_text(name)
    source=Path(runner.__file__).parent
    monkeypatch.setattr(runner.route,'environment',lambda:{'TELEOP_G4_NODE':str(node),'TELEOP_G4_THREE_VENDOR':str(vendor)})
    monkeypatch.setattr(runner.g4,'load_retention',lambda *args:{})
    monkeypatch.setattr(runner.g4,'storage_preflight',lambda *args:{})
    dependency={'playwright_module':{'resolved_path':str(node)},'chromium_executable':{'resolved_path':str(node)},'g4_network_observer':{'files':[]}}
    monkeypatch.setattr(runner,'complete_browser_dependency_binding',lambda *args:dependency)
    # This test isolates interpreter binding. The exact route names and bytes
    # are checked independently by test_g4_bundle_closure.py.
    assets=dict.fromkeys(runner.BROWSER_ASSET_ROUTES)
    monkeypatch.setattr(runner,'load_served_assets',lambda *args:(assets,{'client_bundle':'test'}))
    selected=runner.runner_python();binding_calls=[]
    identity=runner.route.runtime_identity()
    monkeypatch.setattr(runner.route,'runtime_identity',lambda:identity)
    def source_binding(minimal,root,extra):
        assert Path(selected) in extra
        binding_calls.append(tuple(extra))
        return {str(Path(selected).resolve()):runner.pins.digest(selected)}
    monkeypatch.setattr(runner.route,'source_binding',source_binding)
    monkeypatch.setattr(moving_endurance,'build_course',lambda original:{})
    monkeypatch.setattr(moving_endurance,'validate_course',lambda motif:None)
    monkeypatch.setattr(runner.g4,'build_course',lambda *args,**kwargs:{})
    monkeypatch.setattr(runner.g4,'validate_course',lambda course:None)
    commands=[]
    def build_course(argv,**kwargs):
        commands.append(argv)
        Path(argv[argv.index('--output')+1]).write_text('{}')
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(runner.subprocess,'run',build_course)
    out=tmp_path/'prepared'
    result=runner.prepare(candidate=candidate,minimal=source,cold_audit=None,output=out,owner_cpu=0,diagnostic=True)
    assert not (candidate/'.venv').exists() and binding_calls
    assert commands[0][:3]==[selected,'-B',str(source/'qualification_course.py')]
    assert result['owner_argv'][:3]==[selected,'-B',str(source/'preview.py')]
    before=json.loads((out/'source-before.json').read_text())
    assert before[selected]==runner.pins.digest(selected)
    assert before[str(Path(selected).resolve())]==runner.pins.digest(selected)
    # A second invocation with another interpreter must fail before launching children.
    other=tmp_path/'different-python';other.write_text('different');other.chmod(0o755)
    monkeypatch.setattr(runner,'runner_python',lambda:str(other))
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *a,**k:pytest.fail('child launched with wrong interpreter'))
    with pytest.raises(ValueError,match='prepared_owner_argv_exact'):
        runner.run(candidate=candidate,minimal=source,output=out,owner_cpu=0)
    assert not (out/'storage-preflight-before-run.json').exists()


@pytest.mark.parametrize('mode',['prepare','run'])
def test_original_cli_needs_no_python_flag(mode,monkeypatch,capsys):
    called=[]
    def action(**kwargs):
        called.append(kwargs);return {'scoped_pass':True}
    monkeypatch.setattr(runner,mode,action)
    args=['g4_runner.py',mode,'--candidate','/c','--minimal','/m','--output','/o','--owner-cpu','2']
    if mode=='prepare':args.append('--diagnostic')
    monkeypatch.setattr(sys,'argv',args)
    assert runner.main()==0 and len(called)==1
    assert 'python' not in called[0] and called[0]['owner_cpu']==2
    assert json.loads(capsys.readouterr().out)['scoped_pass'] is True


def test_interpreter_link_retarget_and_bytes_are_fenced(tmp_path,monkeypatch):
    a=tmp_path/'python-a';b=tmp_path/'python-b';a.write_bytes(b'identical');b.write_bytes(b'identical')
    a.chmod(0o755);b.chmod(0o755)
    selected=tmp_path/'python';selected.symlink_to(a.name)
    with monkeypatch.context() as m:
        m.setattr(sys,'executable',str(selected))
        assert runner.runner_python()==str(selected)
        identity=runner.route.runtime_identity()
        assert identity['executable']==runner.pins.reference(a)
        binding={str(selected):runner.pins.digest(selected),str(a):runner.pins.digest(a)}
        runner.route.unchanged(binding)
        selected.unlink();selected.symlink_to(b.name)
        # Equal bytes still yield a different resolved identity.
        assert runner.route.runtime_identity()!=identity
        runner.route.unchanged(binding)
        b.write_bytes(b'changed')
        with pytest.raises(ValueError,match='source/build/config drift'):
            runner.route.unchanged(binding)
