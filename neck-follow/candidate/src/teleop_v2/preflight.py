"""MuJoCo-only artifact/model/initial-clearance admission before execution."""

from __future__ import annotations

import ast
from pathlib import Path
import time

from .evidence import digest, source_manifest


def inspect_candidate(root: Path) -> dict:
    """Reject physical owner imports even if they would otherwise be optional."""
    forbidden = ("feathersdk", "can", "pyzed", "sdk020", "supervised_joint_owner", "physical_service")
    hits = []
    for path in (root / "src").rglob("*.py"):
        for node in ast.walk(ast.parse(path.read_text())):
            names = []
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""]
            for name in names:
                if any(part in forbidden for part in name.split(".")):
                    hits.append({"file": str(path.relative_to(root)), "line": node.lineno, "import": name})
    return {"verdict": "Fail" if hits else "Pass", "forbidden_imports": hits,
            "scope": "static candidate imports; no physical owner exists in supported path"}


def preflight(root: Path) -> dict:
    started = time.monotonic_ns()
    report = {"plant": "MuJoCo only", "movement_authorized": False,
              "source": source_manifest(root), "import_boundary": inspect_candidate(root), "checks": {}}
    if report["import_boundary"]["verdict"] != "Pass":
        report.update(verdict="Fail", reason="physical_import_rejected")
        return report
    try:
        from .model import RobotModel
        from .plant import MujocoPlant
        from .planner import CollisionValidator
        model = RobotModel()
        plant = MujocoPlant(model)
        clear, margin, queries = CollisionValidator(model).static_clearance(plant.data.qpos)
        report["model_identity"] = model.identity
        report["profile_identity"] = model.profile.raw["identity"]
        report["profile_sha256"] = digest(root / "profiles" / "simulation.json")
        report["enabled_capabilities"] = model.profile.raw["enabled_capabilities"]
        report["checks"] = {"model_profile_assets": True, "initial_geometry_clearance": bool(clear),
                            "initial_joint_reserve": plant.measured_constraints()["joint_reserve"]}
        report["clearance"] = {"minimum_margin_m": margin, "queries": queries}
        report["verdict"] = "Pass" if all(report["checks"].values()) else "Fail"
        report["reason"] = "initial_checks_passed" if clear else "initial_geometry_clearance"
        report["limitations"] = ["preflight does not qualify actuator tracking or measured braking",
                                 "no headset presentation, calibration, permission or grab is supplied"]
    except Exception as error:
        report.update(verdict="Fail", reason=type(error).__name__, detail=str(error)[:1000])
    report["duration_s"] = (time.monotonic_ns()-started)/1e9
    return report
