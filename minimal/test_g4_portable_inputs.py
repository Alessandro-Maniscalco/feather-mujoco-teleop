"""Portable G4 selections keep executable and vendor identity fences."""
import hashlib
import pytest
import g4_runner as runner


def test_node_override_records_invoked_link_and_exact_resolved_bytes(tmp_path):
    binary=tmp_path/'node-v1';binary.write_bytes(b'fake-node-v1');binary.chmod(0o755)
    invoked=tmp_path/'node';invoked.symlink_to(binary.name)
    binding=runner.node_binding({'TELEOP_G4_NODE':str(invoked)})
    assert binding['invoked_path']==str(invoked)
    assert binding['resolved_file']=={'path':str(binary),'sha256':hashlib.sha256(binary.read_bytes()).hexdigest()}
    runner.pins.verify(binding['resolved_file'])
    binary.write_bytes(b'fake-node-v2')
    with pytest.raises(ValueError,match='changed pinned file'):
        runner.pins.verify(binding['resolved_file'])


def test_node_override_rejects_relative_missing_and_nonexecutable(tmp_path):
    binary=tmp_path/'node';binary.write_bytes(b'fake')
    for path in ('relative-node',str(tmp_path/'missing'),str(binary)):
        with pytest.raises(ValueError,match='reviewed_executable_node_required'):
            runner.node_binding({'TELEOP_G4_NODE':path})


def test_vendor_override_selects_and_checks_original_bytes(tmp_path):
    vendor=tmp_path/'three';vendor.mkdir()
    module=vendor/'three.module.js';module.write_bytes(b'module-v1')
    core=vendor/'three.core.js';core.write_bytes(b'core-v1')
    root=runner.vendor_root_binding({'TELEOP_G4_THREE_VENDOR':str(vendor)})
    assert root==vendor.resolve()
    before={str(p):runner.pins.digest(p) for p in (module,core)}
    runner.route.unchanged(before)
    core.write_bytes(b'core-v2')
    with pytest.raises(ValueError,match='source/build/config drift'):
        runner.route.unchanged(before)
    core.unlink()
    with pytest.raises(ValueError,match='canonical_three_vendor_files_required'):
        runner.vendor_root_binding({'TELEOP_G4_THREE_VENDOR':str(vendor)})
    with pytest.raises(ValueError,match='absolute_three_vendor_directory_required'):
        runner.vendor_root_binding({'TELEOP_G4_THREE_VENDOR':'relative/three'})


def test_prepare_uses_selected_vendor_before_acquiring_output(tmp_path,monkeypatch):
    candidate=tmp_path/'candidate'
    python=candidate/'.venv/bin/python';python.parent.mkdir(parents=True);python.write_bytes(b'python')
    wire=candidate/'operator/camera/control-wire.mjs';wire.parent.mkdir(parents=True);wire.write_bytes(b'wire')
    node=tmp_path/'node';node.write_bytes(b'node');node.chmod(0o755)
    vendor=tmp_path/'three';vendor.mkdir()
    for name in ('three.module.js','three.core.js'):(vendor/name).write_bytes(name.encode())
    monkeypatch.setattr(runner.route,'environment',lambda:{'TELEOP_G4_NODE':str(node),'TELEOP_G4_THREE_VENDOR':str(vendor)})
    monkeypatch.setattr(runner.g4,'load_retention',lambda *args:{})
    monkeypatch.setattr(runner.g4,'storage_preflight',lambda *args:{})
    monkeypatch.setattr(runner,'complete_browser_dependency_binding',lambda *args:{})
    class Observed(Exception):pass
    def check_assets(selected_candidate,selected_vendor):
        assert selected_candidate==candidate.resolve() and selected_vendor==vendor.resolve()
        raise Observed
    monkeypatch.setattr(runner,'load_served_assets',check_assets)
    output=tmp_path/'out'
    with pytest.raises(Observed):
        runner.prepare(candidate=candidate,minimal=runner.Path(runner.__file__).parent,
                       cold_audit=None,output=output,owner_cpu=0,diagnostic=True)
    assert not output.exists()
