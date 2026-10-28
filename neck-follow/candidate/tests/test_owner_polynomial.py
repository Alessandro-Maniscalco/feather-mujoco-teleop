"""Owner representation, startup admission and unchanged worker boundaries."""
import gc
import json
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
import pytest

from teleop_v2 import owner_polynomial as owner
from teleop_v2.motion import PolynomialPhase, PolynomialTrajectory
from teleop_v2.polynomial_codec import decode_polynomial, encode_polynomial
from teleop_v2.runtime import _context_executor, context_forecast, context_state, future_path, future_state
from test_candidate_runtime import START, due, rig
from test_result_ingress import pending_result


def encoded_path():
    return encode_polynomial(PolynomialTrajectory(.1, tuple(
        (PolynomialPhase(.1, float(i)/10, .01, .02, .03),) for i in range(7))))


def exact_state(a, b):
    for field in ("position", "velocity", "acceleration"):
        assert getattr(a, field).tobytes() == getattr(b, field).tobytes()


def committed():
    runtime, intent = rig()
    due(runtime, intent, .15)
    payload = runtime.pending["left"].result.payload
    encoded = encode_polynomial(payload.pop("path"))
    payload["path_bytes"] = encoded
    pending_result(runtime)
    # DeferredResult materialization owns a new immutable bytes object across
    # the process boundary. Identity is retained from actual owner decode.
    received = []
    decode = runtime._decode_owner_polynomial
    def capture(data):
        received.append(data)
        return decode(data)
    runtime._decode_owner_polynomial = capture
    runtime._commit_due(START)
    assert runtime.stats["commits"] == 1
    assert len(received) == 1 and received[0] == encoded
    return runtime, received[0]


def test_export_keeps_original_bytes_and_has_no_mutable_alias():
    encoded = encoded_path()
    expected = decode_polynomial(encoded)
    native = owner.load().decode(encoded)
    first, second = native.export(), native.export()
    assert type(first) is type(second) is PolynomialTrajectory
    assert first is not second and first.axes[0][0] is not second.axes[0][0]
    assert encode_polynomial(first) == encode_polynomial(second) == encoded
    object.__setattr__(first.axes[0][0], "position", 999.)
    object.__setattr__(first, "duration", 999.)
    for state in (native.sample(.05), second.sample(.05)):
        for field in ("position", "velocity", "acceleration"):
            getattr(state, field)[:] = 999.
    del encoded, first, second
    gc.collect()
    exact_state(native.sample(.05), expected.sample(.05))
    assert encode_polynomial(native.export()) == encode_polynomial(expected)


def test_owner_type_is_final_without_mutation_construction_or_serialization():
    import pickle
    native = owner.load().decode(encoded_path())
    for operation in (lambda: type(native)(), lambda: object.__new__(type(native)),
                      lambda: type("Derived", (type(native),), {}), lambda: vars(native),
                      lambda: setattr(native, "duration", 1.), lambda: setattr(type(native), "sample", None),
                      lambda: setattr(native, "export", None), lambda: pickle.dumps(native),
                      lambda: memoryview(native)):
        with pytest.raises((TypeError, AttributeError)):
            operation()


@pytest.mark.parametrize("value", [True, np.float64(.1), type("Float", (float,), {})(.1)])
def test_owner_sample_scope_rejects_foreign_numeric_conversion(value):
    with pytest.raises(TypeError):
        owner.load().decode(encoded_path()).sample(value)


def test_owner_commit_context_and_direct_future_path_keep_worker_polynomial():
    runtime, encoded = committed()
    reference = runtime.references["left"]
    assert type(reference.path).__module__ == "_owner_polynomial"
    assert runtime._reference_paths["left"][0] is reference.path
    assert runtime._reference_paths["left"][1] is encoded
    context = runtime._reference_context("left")
    assert context.path_bytes is encoded
    restored = _context_executor(context, reference.profile)
    assert type(restored.path) is PolynomialTrajectory
    for delay in (0., .002, .01, .2):
        exact_state(context_state(context, delay, START, reference.profile), future_state(reference, delay, START))
        assert context_forecast(context, delay, START, reference.profile).to_dict() == future_path(reference, delay, START).to_dict()
    reference.advance(.002, START+2_000_000)
    reference.brake()
    assert reference.mode == "braking"


def test_schedule_uses_cached_bytes_without_native_sampling_export_or_file_reads(monkeypatch):
    runtime, encoded = committed()
    submitted = []
    class Worker:
        def submit(self, job):
            submitted.append(job)
            return True
    runtime.workers = {"left": Worker()}
    calls = []
    path = runtime.references["left"].path
    def profile(frame, event, arg):
        if event == "c_call" and getattr(arg, "__self__", None) is path:
            calls.append(arg.__name__)
    def forbidden(*args, **kwargs):
        raise AssertionError("startup loader/filesystem entered owner work")
    monkeypatch.setattr(owner, "load", forbidden)
    monkeypatch.setattr(Path, "read_bytes", forbidden)
    monkeypatch.setattr(Path, "read_text", forbidden)
    previous = sys.getprofile()
    sys.setprofile(profile)
    try:
        runtime._schedule(START)
    finally:
        sys.setprofile(previous)
    assert calls == [] and len(submitted) == 1
    assert submitted[0].payload["references"]["left"].path_bytes is encoded


def test_native_admission_and_advance_do_not_reenter_startup_loader(monkeypatch):
    runtime, intent = rig()
    due(runtime, intent, .15)
    payload = runtime.pending["left"].result.payload
    payload["path_bytes"] = encode_polynomial(payload.pop("path"))
    pending_result(runtime)
    def forbidden(*args, **kwargs):
        raise AssertionError("filesystem or loader entered owner admission")
    monkeypatch.setattr(owner, "load", forbidden)
    monkeypatch.setattr(Path, "read_bytes", forbidden)
    monkeypatch.setattr(Path, "read_text", forbidden)
    runtime._commit_due(START)
    assert runtime.stats["commits"] == 1
    runtime.references["left"].advance(.002, START+2_000_000)


def test_backend_is_cached_with_independent_diagnostic_value():
    backend = owner.load()
    assert owner.load() is backend
    receipt = backend.diagnostics()
    receipt["binary_sha256"] = "changed"
    assert backend.diagnostics()["binary_sha256"] != "changed"
    with pytest.raises(Exception):
        backend.decode = decode_polynomial


def test_dependency_change_has_distinct_artifact_path_and_preserves_old_build(monkeypatch):
    binary, metadata = owner.artifact_paths()
    original = (binary.read_bytes(), metadata.read_bytes())
    dependencies = owner._dependencies()
    dependencies["motion_sha256"] = "0"*64
    monkeypatch.setattr(owner, "_dependencies", lambda: dependencies)
    changed_binary, changed_metadata = owner.artifact_paths()
    assert changed_binary != binary and changed_metadata != metadata
    assert not changed_binary.exists() and not changed_metadata.exists()
    with pytest.raises(RuntimeError, match="explicit_build_required"):
        owner._validate_artifact()
    assert (binary.read_bytes(), metadata.read_bytes()) == original


def test_required_backend_failure_precedes_plant_construction(monkeypatch):
    from teleop_v2 import runtime
    def absent():
        raise RuntimeError("explicit_build_missing")
    def plant_forbidden(*args, **kwargs):
        pytest.fail("plant constructed before backend admission")
    monkeypatch.setattr(owner, "load", absent)
    monkeypatch.setattr(runtime, "MujocoPlant", plant_forbidden)
    with pytest.raises(RuntimeError, match="explicit_build_missing"):
        runtime.SimulationRuntime(workers=False)


@pytest.mark.parametrize("mutation", ["missing_binary", "missing_receipt", "binary", "json", "source",
    "loader", "dependency", "linked_library", "name", "configuration", "oversize", "schema_bool", "scope"])
def test_startup_refuses_missing_corrupt_and_mismatched_artifacts(tmp_path, monkeypatch, mutation):
    binary, metadata = owner.artifact_paths()
    shutil.copyfile(binary, tmp_path/binary.name)
    shutil.copyfile(metadata, tmp_path/metadata.name)
    monkeypatch.setattr(owner, "BUILD_DIR", tmp_path)
    target, receipt_path = owner.artifact_paths()
    receipt = json.loads(receipt_path.read_text())
    if mutation == "missing_binary": target.unlink()
    elif mutation == "missing_receipt": receipt_path.unlink()
    elif mutation == "binary": target.write_bytes(b"not an extension")
    elif mutation == "json": receipt_path.write_text("not json")
    elif mutation == "oversize": receipt_path.write_text(" "*65537)
    else:
        if mutation == "source": receipt["configuration"]["source_sha256"] = "0"*64
        elif mutation == "loader": receipt["loader_sha256"] = "0"*64
        elif mutation == "dependency": receipt["dependencies"]["python_sha256"] = "0"*64
        elif mutation == "linked_library": receipt["linked_libraries"] = {str(tmp_path/"missing.so"): "0"*64}
        elif mutation == "name": receipt["binary_name"] = "other.so"
        elif mutation == "configuration": receipt["configuration"]["flags"] = ["-ffast-math"]
        elif mutation == "schema_bool": receipt["schema"] = True
        elif mutation == "scope": del receipt["scope"]
        receipt_path.write_text(json.dumps(receipt))
    with pytest.raises(RuntimeError):
        owner._validate_artifact()


@pytest.mark.parametrize("mutation", ["version", "platform", "machine", "abi", "interpreter"])
def test_startup_refuses_unqualified_host(monkeypatch, mutation):
    if mutation == "version": monkeypatch.setattr(sys, "version_info", (3,12,4))
    elif mutation == "platform": monkeypatch.setattr(sys, "platform", "darwin")
    elif mutation == "machine": monkeypatch.setattr(owner.platform, "machine", lambda: "aarch64")
    elif mutation == "abi": monkeypatch.setattr(owner.sysconfig, "get_config_var", lambda _: "bad")
    else:
        import _xxsubinterpreters
        monkeypatch.setattr(_xxsubinterpreters, "get_current", lambda: -1)
    with pytest.raises(RuntimeError):
        owner.load()


@pytest.mark.parametrize("preload", [False, True])
@pytest.mark.parametrize("isolated", [False, True])
def test_extension_and_loader_refuse_subinterpreters_before_and_after_main_load(preload, isolated):
    binary, _ = owner.artifact_paths()
    script = f'''
import _xxsubinterpreters as sub, sys
from teleop_v2.owner_polynomial import load
if {preload!r}: load()
interpreter = sub.create(isolated={isolated!r})
code = """
import importlib.util, sys
sys.path.insert(0, {str(Path(owner.__file__).parents[1])!r})
try:
    from teleop_v2.owner_polynomial import load
    load()
except RuntimeError as error:
    assert 'main_interpreter' in str(error), str(error)
else: raise AssertionError('loader admitted subinterpreter')
try:
    spec = importlib.util.spec_from_file_location('_owner_polynomial', {str(binary)!r})
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
except ImportError: pass
else: raise AssertionError('native module admitted subinterpreter')
"""
try: sub.run_string(interpreter, code)
finally: sub.destroy(interpreter)
'''
    result = subprocess.run([sys.executable, "-B", "-c", script], text=True, capture_output=True, timeout=10)
    assert result.returncode == 0, result.stdout+result.stderr
