"""Explicitly built, startup-admitted immutable owner polynomial representation.

Only the owner uses this decoder. Workers keep polynomial_codec. Admission is
performed once per process before plant construction; control retains a native
callable and performs no imports, artifact checks or Python fallback.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import sysconfig
from typing import Callable

SOURCE = Path(__file__).with_name("_owner_polynomial.c")
BUILD_DIR = Path(__file__).resolve().parents[2] / "qualification/build"
MODULE = "_owner_polynomial"
SCOPE = "Linux x86_64 CPython3.12.3 main interpreter; owner float/int sampling only"
FLAGS = ("-std=c11", "-O2", "-fno-fast-math", "-ffp-contract=off", "-fno-builtin-pow",
         "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-missing-field-initializers", "-shared", "-fPIC")
_BACKEND = None


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def _check_host():
    if (sys.implementation.name != "cpython" or sys.version_info[:3] != (3, 12, 3)
            or sys.platform != "linux" or platform.machine() != "x86_64"
            or sysconfig.get_config_var("SOABI") != "cpython-312-x86_64-linux-gnu"):
        raise RuntimeError("unsupported_owner_polynomial_host")
    import _xxsubinterpreters
    if _xxsubinterpreters.get_current() != _xxsubinterpreters.get_main():
        raise RuntimeError("owner_polynomial_requires_main_interpreter")


def _configuration():
    return {"schema": 1, "module": MODULE, "source_sha256": _sha(SOURCE), "loader_sha256": _sha(__file__),
            "flags": list(FLAGS), "soabi": sysconfig.get_config_var("SOABI"),
            "ext_suffix": sysconfig.get_config_var("EXT_SUFFIX"), "dependencies": _dependencies()}


def artifact_paths():
    configuration = _configuration()
    identity = hashlib.sha256(_canonical(configuration).encode()).hexdigest()[:20]
    stem = "owner-polynomial-" + identity
    return BUILD_DIR / (stem + configuration["ext_suffix"]), BUILD_DIR / (stem + ".json")


def _dependencies():
    import numpy
    from numpy._core import _multiarray_umath
    from . import motion, polynomial_codec
    return {"python_version": sys.version, "python_sha256": _sha(Path(sys.executable).resolve()),
            "numpy_version": numpy.__version__, "numpy_core_sha256": _sha(_multiarray_umath.__file__),
            "motion_sha256": _sha(motion.__file__), "codec_sha256": _sha(polynomial_codec.__file__)}


def build():
    """Explicit qualification command only; never called by load()."""
    _check_host()
    target, receipt_path = artifact_paths()
    if target.exists() or receipt_path.exists():
        raise FileExistsError("owner_polynomial_artifact_already_exists")
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + f".{os.getpid()}.tmp")
    compiler = Path(shutil.which("gcc") or "gcc").resolve()
    header = Path(sysconfig.get_paths()["include"]) / "internal/pycore_pymath.h"
    configuration = _configuration()
    command = [str(compiler), *FLAGS, "-I" + sysconfig.get_paths()["include"],
               str(SOURCE), "-o", str(temporary), "-lm"]
    try:
        completed = subprocess.run(command, check=True, capture_output=True, text=True)
        linked = subprocess.check_output(["ldd", str(temporary)], text=True)
        libraries = {}
        for line in linked.splitlines():
            paths = [word for word in line.split() if word.startswith("/")]
            for path in paths:
                libraries[str(Path(path).resolve())] = _sha(path)
        if not libraries:
            raise RuntimeError("owner_polynomial_linked_libraries_missing")
        receipt = {"schema": 1, "configuration": configuration, "dependencies": _dependencies(),
                   "loader_sha256": _sha(__file__), "binary_sha256": _sha(temporary),
                   "binary_name": target.name, "compiler_path": str(compiler),
                   "compiler_sha256": _sha(compiler), "compiler_version": subprocess.check_output(
                       [str(compiler), "--version"], text=True).splitlines()[0],
                   "command": command, "stdout": completed.stdout, "stderr": completed.stderr,
                   "errno_header": {"path": str(header), "sha256": _sha(header), "text": header.read_text()},
                   "linked_libraries": libraries, "ldd": linked,
                   "scope": SCOPE}
        if configuration != _configuration():
            raise RuntimeError("owner_polynomial_build_source_changed")
        os.replace(temporary, target)
        # Existing evidence/artifacts are never overwritten; a failed receipt
        # write leaves an explicitly incomplete build that load() refuses.
        with receipt_path.open("x") as output:
            output.write(json.dumps(receipt, indent=2) + "\n")
        if json.loads(receipt_path.read_text()) != receipt or _sha(target) != receipt["binary_sha256"]:
            raise RuntimeError("owner_polynomial_build_readback_failed")
        return {"binary": str(target), "metadata": str(receipt_path), **receipt}
    finally:
        temporary.unlink(missing_ok=True)


def _validate_artifact():
    """Read and validate only during explicit startup admission."""
    target, receipt_path = artifact_paths()
    if not target.is_file() or not receipt_path.is_file():
        raise RuntimeError("owner_polynomial_explicit_build_required")
    try:
        if target.is_symlink() or receipt_path.is_symlink() or receipt_path.stat().st_size > 65536:
            raise ValueError("invalid_owner_polynomial_artifact_file")
        receipt = json.loads(receipt_path.read_text())
        valid = (type(receipt) is dict and type(receipt["schema"]) is int and receipt["schema"] == 1
                 and _canonical(receipt["configuration"]) == _canonical(_configuration())
                 and receipt["binary_name"] == target.name and receipt["binary_sha256"] == _sha(target)
                 and receipt["loader_sha256"] == _sha(__file__)
                 and _canonical(receipt["dependencies"]) == _canonical(_dependencies())
                 and receipt["scope"] == SCOPE
                 and type(receipt["linked_libraries"]) is dict and 1 <= len(receipt["linked_libraries"]) <= 16
                 and all(type(path) is str and Path(path).is_absolute() and type(expected) is str
                         and len(expected) == 64 and all(c in "0123456789abcdef" for c in expected)
                         for path, expected in receipt["linked_libraries"].items())
                 and all(_sha(path) == expected for path, expected in receipt["linked_libraries"].items()))
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        raise RuntimeError("invalid_owner_polynomial_artifact") from error
    if not valid:
        raise RuntimeError("invalid_owner_polynomial_artifact")
    return target, receipt_path, receipt


@dataclass(frozen=True)
class OwnerPolynomialBackend:
    decode: Callable
    receipt_json: str

    def diagnostics(self):
        """Return an independent startup trace value, never shared mutable state."""
        return json.loads(self.receipt_json)


def load() -> OwnerPolynomialBackend:
    """Admit one exact artifact per process; no hot reload or silent fallback.

    An already admitted process retains its original module. Replacing build
    inputs requires a fresh process and a new qualification, not repeated reads
    while the owner is active.
    """
    global _BACKEND
    _check_host()
    if _BACKEND is not None:
        return _BACKEND
    target, metadata, receipt = _validate_artifact()
    if MODULE in sys.modules:
        raise RuntimeError("owner_polynomial_unadmitted_module")
    spec = importlib.util.spec_from_file_location(MODULE, target)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    sys.modules[MODULE] = module
    diagnostics = {"backend": "native_packed_owner_v1", "binary": str(target),
                   "binary_sha256": receipt["binary_sha256"], "metadata_sha256": _sha(metadata),
                   "source_sha256": receipt["configuration"]["source_sha256"],
                   "scope": receipt["scope"]}
    _BACKEND = OwnerPolynomialBackend(module.decode, _canonical(diagnostics))
    return _BACKEND


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", action="store_true", required=True)
    parser.parse_args()
    print(json.dumps(build(), indent=2))
