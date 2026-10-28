"""Bounded, hash-addressed trial evidence. No runtime control authority."""

from __future__ import annotations

import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import signal
import subprocess
import time
from datetime import datetime, timezone


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def canonical(value: object) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def atomic_json(path: Path, value: object) -> None:
    """One writer, same-filesystem replacement, durable before acknowledgement."""
    data = canonical(value) + b"\n"
    temporary = path.with_name(path.name + ".pending")
    with temporary.open("wb") as output:
        output.write(data)
        output.flush()
        os.fsync(output.fileno())
    os.replace(temporary, path)
    descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def source_manifest(root: Path) -> dict:
    """Explicit source allowlist excludes credentials, environment and trial output."""
    files = []
    for directory in ("src", "tests", "tools", "profiles", "schemas", "operator"):
        base = root / directory
        if base.exists():
            files.extend(p for p in base.rglob("*") if p.is_file()
                         and not {"__pycache__", "node_modules", ".local"}.intersection(p.relative_to(base).parts)
                         and p.suffix not in (".pyc", ".so", ".pem", ".key"))
    # Tests execute these helpers too. Do not recurse into trial output, which
    # would include mutable evidence and unrelated captured configuration.
    qualification = root / "qualification"
    if qualification.exists():
        files.extend(p for p in qualification.iterdir() if p.is_file()
                     and p.suffix in (".py", ".c", ".cpp", ".sh"))
        files.extend(p for p in (qualification / "fixtures").rglob("*")
                     if p.is_file() and "__pycache__" not in p.parts)
        files.extend(p for p in (qualification / "build").glob("*.json") if p.is_file())
    inputs = qualification / "test-inputs.json"
    declared_inputs = {}
    if inputs.exists():
        if inputs.is_symlink() or inputs.stat().st_size > 32768:
            raise ValueError("invalid_test_input_catalog")
        declared_inputs = json.loads(inputs.read_text())
        if not isinstance(declared_inputs, dict) or len(declared_inputs) > 64:
            raise ValueError("invalid_test_input_catalog")
        files.append(inputs)
        for name, expected in declared_inputs.items():
            relative = Path(name)
            if (not isinstance(name, str) or len(name) > 512 or relative.is_absolute()
                    or relative.as_posix() != name or ".." in relative.parts
                    or not (name.startswith("evidence/") or name.startswith("qualification/evidence/"))
                    or not isinstance(expected, str) or len(expected) != 64
                    or any(c not in "0123456789abcdef" for c in expected)):
                raise ValueError("invalid_test_input_path_or_hash")
            path = root / relative
            if any(root.joinpath(*relative.parts[:i]).is_symlink()
                   for i in range(1, len(relative.parts) + 1)):
                raise ValueError("symlink_test_input")
            if path.is_file():
                files.append(path)
    files.extend(p for p in (root / "pyproject.toml", root / "uv.lock") if p.is_file())
    hashes = {str(p.relative_to(root)): digest(p) for p in sorted(set(files))}
    runtime_artifacts = {str(p.relative_to(root)): digest(p)
        for p in sorted((qualification / "build").glob("*"))
        if p.is_file() and (p.suffix == ".so" or os.access(p, os.X_OK))}
    dependencies = {dist.metadata["Name"]: dist.version for dist in importlib.metadata.distributions()}
    return {"schema": 1, "source_sha256": hashlib.sha256(canonical(hashes)).hexdigest(),
            "files": hashes, "runtime_artifacts": runtime_artifacts,
            "declared_test_input_mismatches": [name for name, expected in declared_inputs.items()
                                               if hashes.get(name) != expected],
            "runtime_artifacts_sha256": hashlib.sha256(canonical(runtime_artifacts)).hexdigest(),
            "dependencies": dict(sorted(dependencies.items())),
            "python": platform.python_version(), "platform": platform.platform(),
            "at_utc": datetime.now(timezone.utc).isoformat()}


def _stop_owned_group(process: subprocess.Popen) -> list[str]:
    """Only valid for the new session created by Trial.run."""
    sent = []
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    else:
        sent.append("SIGTERM")
        deadline = time.monotonic()+.25
        while time.monotonic() < deadline:
            process.poll()  # Reap the direct child; remaining group members still count.
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                break
            time.sleep(.01)
        try:
            os.killpg(process.pid, signal.SIGKILL)
            sent.append("SIGKILL")
        except ProcessLookupError:
            pass
    process.wait(timeout=1)
    return sent


class Trial:
    """Create-once trial directory; failures and partial output are never overwritten."""

    def __init__(self, root: Path, name: str, *, route: str, substitutions: list[str],
                 configuration: dict | None = None):
        if not name or any(c not in "abcdefghijklmnopqrstuvwxyz0123456789-_" for c in name):
            raise ValueError("invalid_trial_name")
        self.source_root = root.resolve()
        self.path = self.source_root / "evidence" / name
        self.path.mkdir(parents=True, exist_ok=False)
        self.manifest = source_manifest(self.source_root)
        if self.manifest["declared_test_input_mismatches"]:
            raise ValueError("declared_test_input_mismatch:" + ",".join(self.manifest["declared_test_input_mismatches"]))
        self.manifest.update({"trial_id": name, "route": route, "substitutions": substitutions,
                              "configuration": configuration or {}, "plant": "MuJoCo only"})
        atomic_json(self.path / "manifest.json", self.manifest)

    def run(self, argv: list[str], *, timeout_s: float = 180, stem: str = "run",
            environment: dict[str, str] | None = None) -> dict:
        if not stem.replace("_", "").replace("-", "").isalnum():
            raise ValueError("invalid_output_stem")
        if (self.path / "result.json").exists() or (self.path / "integrity.json").exists():
            raise RuntimeError("trial_already_sealed")
        if any((self.path / f"{stem}.{suffix}").exists() for suffix in ("stdout", "stderr", "json")):
            raise FileExistsError("trial_output_already_exists")
        start = time.monotonic_ns()
        cleanup_signals = []
        with (self.path / f"{stem}.stdout").open("xb") as stdout, (self.path / f"{stem}.stderr").open("xb") as stderr:
            process = subprocess.Popen(argv, cwd=self.source_root, stdout=stdout, stderr=stderr,
                                       env=environment, start_new_session=True)
            try:
                code, timed_out = process.wait(timeout=timeout_s), False
            except subprocess.TimeoutExpired:
                code, timed_out = None, True
            finally:
                # Also covers interrupted qualification and its descendants.
                cleanup_signals = _stop_owned_group(process)
        result = {"argv": argv, "exit_code": code, "timed_out": timed_out,
                  "owned_process_group": process.pid, "cleanup_signals": cleanup_signals,
                  "duration_s": (time.monotonic_ns() - start) / 1e9,
                  "process_verdict": "Pass" if code == 0 else "Fail"}
        atomic_json(self.path / f"{stem}.json", result)
        return result

    def seal(self, result: dict) -> dict:
        if (self.path / "result.json").exists() or (self.path / "integrity.json").exists():
            raise RuntimeError("trial_already_sealed_or_partial_seal")
        current = source_manifest(self.source_root)
        result = dict(result)
        result["source_changed_during_trial"] = current["source_sha256"] != self.manifest["source_sha256"]
        result["runtime_artifacts_changed_during_trial"] = current["runtime_artifacts_sha256"] != self.manifest["runtime_artifacts_sha256"]
        if result["source_changed_during_trial"] or result["runtime_artifacts_changed_during_trial"]:
            result["verdict"] = "Incomplete"
            result["reason"] = "source_changed_during_trial" if result["source_changed_during_trial"] else "runtime_artifacts_changed_during_trial"
        atomic_json(self.path / "result.json", result)
        files = {str(p.relative_to(self.path)): digest(p) for p in sorted(self.path.rglob("*"))
                 if p.is_file() and p.name != "integrity.json"}
        atomic_json(self.path / "integrity.json", {"schema": 1, "files": files})
        return result


def verify_trial(path: Path) -> dict:
    try:
        index = json.loads((path / "integrity.json").read_text())
        if not isinstance(index, dict) or index.get("schema") != 1 or not isinstance(index.get("files"), dict):
            raise ValueError("invalid_integrity_schema")
        files = index["files"]
        missing = [name for name in ("manifest.json", "result.json") if name not in files]
        errors = ["missing_required:" + name for name in missing]
        actual = {str(p.relative_to(path)) for p in path.rglob("*") if p.is_file() and p.name != "integrity.json"}
        errors.extend("unlisted:" + name for name in sorted(actual - files.keys()))
        for name, expected in files.items():
            candidate = (path / name).resolve()
            if not candidate.is_relative_to(path.resolve()):
                errors.append("invalid_path:" + name)
            elif not isinstance(expected, str) or len(expected) != 64 or any(c not in "0123456789abcdef" for c in expected):
                errors.append("invalid_hash:" + name)
            elif not candidate.is_file():
                errors.append("missing:" + name)
            elif digest(candidate) != expected:
                errors.append("corrupt:" + name)
        return {"verdict": "Fail" if errors else "Pass", "errors": errors}
    except (OSError, ValueError, KeyError, TypeError) as error:
        return {"verdict": "Incomplete", "errors": [type(error).__name__ + ":" + str(error)]}
