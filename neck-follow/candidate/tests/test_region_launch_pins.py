"""Native stopping launch pins are independent of configuration/certificate hashes."""
from pathlib import Path
from dataclasses import asdict
import hashlib,json
import pytest
from teleop_v2.guard_launch import validated_kernel_pin
from test_simple_body_runtime import configuration
import body_entry

def pin(tmp_path):
    files={}
    for name in("native_stopping_reserve.py","stopping_reserve_kernel.c","stopping.so","stopping.BUILD.json"):
        p=tmp_path/name;p.write_bytes(("fixture-only-"+name).encode());files[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
    return dict(identity="a"*64,artifacts=files)
@pytest.mark.parametrize("fault",("missing","identity","hash","changed","extra","duplicate","wrongsource"))
def test_incomplete_or_changed_native_artifact_set_refuses_before_import(tmp_path,fault):
    p=pin(tmp_path)
    if fault=="missing":p["artifacts"].pop(next(iter(p["artifacts"])))
    if fault=="identity":p["identity"]="not-a-digest"
    if fault=="hash":p["artifacts"][next(iter(p["artifacts"]))]="b"*64
    if fault=="changed":Path(next(iter(p["artifacts"]))).write_text("modified")
    if fault=="extra":p["implicit_compile"]=True
    if fault=="duplicate":
        original=next(iter(p["artifacts"]));p["artifacts"][str(Path(original).parent/"." /Path(original).name)]=p["artifacts"][original]
        p["artifacts"].pop(next(k for k in p["artifacts"]if k.endswith(".json")))
    if fault=="wrongsource":
        original=next(k for k in p["artifacts"]if k.endswith(".c"));changed=tmp_path/"wrong.c";changed.write_bytes(Path(original).read_bytes());p["artifacts"][str(changed)]=p["artifacts"].pop(original)
    with pytest.raises(ValueError):validated_kernel_pin(p)
def test_exact_four_artifacts_have_explicit_no_auto_upgrade_binding(tmp_path):
    p=pin(tmp_path);assert validated_kernel_pin(p)==p
def declaration(configuration,tmp_path):
    j=json.loads(json.dumps(asdict(configuration)));certificate=tmp_path/"certificate.json";certificate.write_text("{}")
    j["motion_guard"]=dict(path=str(certificate),sha256=hashlib.sha256(certificate.read_bytes()).hexdigest(),stopping_kernel=pin(tmp_path))
    out=tmp_path/"configuration.json";out.write_text(json.dumps(j));return out,j
def test_all_four_new_artifacts_required_in_complete_launch_manifest(configuration,tmp_path):
    path,j=declaration(configuration,tmp_path)
    selected=body_entry.load_configuration(path,configuration.files[0][0])
    assert selected.identity==configuration.identity
    inputs=body_entry.required_inputs(path,selected)
    assert set(j["motion_guard"]["stopping_kernel"]["artifacts"])<=set(map(str,inputs))
    manifest=dict(files={str(p):hashlib.sha256(p.read_bytes()).hexdigest()for p in inputs})
    body_entry.validate_manifest(path,selected,manifest)
    for artifact in j["motion_guard"]["stopping_kernel"]["artifacts"]:
        incomplete=dict(files={p:h for p,h in manifest["files"].items()if p!=artifact})
        with pytest.raises(ValueError,match="complete_body_input_not_pinned"):body_entry.validate_manifest(path,selected,incomplete)
