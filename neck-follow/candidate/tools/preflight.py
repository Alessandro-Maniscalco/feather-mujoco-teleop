#!/usr/bin/env python3
"""Print exact candidate preflight. Acquires no network or hardware owner."""
from pathlib import Path
import json
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from teleop_v2.preflight import preflight

if __name__ == "__main__":
    result = preflight(ROOT)
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result["verdict"] == "Pass" else 1)
