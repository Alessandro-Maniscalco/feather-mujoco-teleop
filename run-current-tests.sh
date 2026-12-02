#!/usr/bin/env bash
# Run the documented development subset; outputs are retained in a fresh temp directory.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
root="$PWD"
mode="${1:-}"
[[ $# -le 1 && ( "$mode" == '' || "$mode" == '--preflight' || "$mode" == '--browser-core' ) ]] || {
  echo 'Usage: bash run-current-tests.sh [--preflight|--browser-core]' >&2
  exit 2
}
node="$(command -v node || true)"
[[ -n "$node" && -x "$node" ]] || { echo 'Install Node first.' >&2; exit 1; }
browser_core=(neck-follow/candidate/operator/camera/test/{session-startup,app-xr-input,xr-input,control-owner,lifecycle-ui,rgb-lifecycle,latency-profile,reset-report}.test.mjs)
if [[ "$mode" == '--browser-core' ]]; then
  exec "$node" --test "${browser_core[@]}"
fi
python="${TELEOP_TEST_PYTHON:-$root/.venv/bin/python}"
[[ "$python" == /* && -x "$python" ]] || { echo 'Install the README dependencies or set TELEOP_TEST_PYTHON to an absolute interpreter path.' >&2; exit 1; }
run_dir="$(mktemp -d "${TMPDIR:-/tmp}/teleop-tests.XXXXXXXX")"
mkdir "$run_dir/monitor" "$run_dir/native"
echo "Test output: $run_dir"
export TELEOP_MINIMAL_TEST_CANDIDATE="$root/neck-follow/candidate" MONITOR_CANDIDATE="$root/neck-follow/candidate"
export MONITOR_OUTPUT="$run_dir/monitor" NATIVE_TEST_OUTPUT="$run_dir/native"
export TELEOP_NODE="$node" TELEOP_PYTHON="$python" TELEOP_RESET_PACKET_OUTPUT="$run_dir/reset-packet.json"
export PYTHONPATH="$root/minimal:$root/neck-follow/candidate/src:$root/neck-follow/candidate/tools:$root/neck-follow/candidate/tests:$root/operator-app"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
fixture="$root/neck-follow/candidate/operator/camera/test/control-wire-fixtures.json"
if [[ ! -f "$fixture" ]]; then
  "$python" -B neck-follow/candidate/operator/camera/test/make-control-wire-fixtures.py "$TELEOP_MINIMAL_TEST_CANDIDATE" "$fixture"
fi
"$python" -B - <<'PY'
from pathlib import Path
import pytest, teleop_v2.model, preview, records, route_qualification
import test_operator_control_stream, test_owned_control
from teleop_v2 import owner_polynomial
root=Path.cwd()
for module in (teleop_v2.model,preview,records,route_qualification,test_operator_control_stream,test_owned_control):
    if not Path(module.__file__).resolve().is_relative_to(root):raise RuntimeError('foreign_import: '+module.__file__)
for path in ('minimal/build/native-driver/driver.so','neck-follow/candidate/profiles/model-manifest.json',
             'neck-follow/candidate/operator/camera/control-http.mjs',
             'neck-follow/candidate/operator/preview/node_modules/three/build/three.module.js'):
    if not Path(path).is_file():raise FileNotFoundError(path)
a,b=owner_polynomial.artifact_paths()
if a.exists()!=b.exists():raise RuntimeError('incomplete_owner_polynomial_build')
if not a.exists():owner_polynomial.build()
owner_polynomial.load()
print('Preflight passed, pytest',pytest.__version__)
PY
mapfile -t tests < CURRENT_TESTS.txt
((${#tests[@]} > 0)) || { echo 'Empty test selection.' >&2; exit 1; }
for test_path in "${tests[@]}"; do [[ -f "$test_path" ]] || { echo "Missing test: $test_path" >&2; exit 1; }; done
"$node" --version
[[ "$mode" == '--preflight' ]] && exit 0
set +e
"$python" -B -m pytest -v -ra -p no:cacheprovider "${tests[@]}" 2>&1 | tee "$run_dir/python.log"
python_status=${PIPESTATUS[0]}
export TELEOP_RESET_PACKET="$TELEOP_RESET_PACKET_OUTPUT"
"$node" --test "${browser_core[@]}" neck-follow/candidate/operator/camera/test/{control-client,control-wire,compact-intent-wire,control-http,control-http-capacity,stream-ack-return,cloud-transport,cloud-pending-body-budget,reset-producer-roundtrip,display-buffer,gravity-view-placement,hold-hint-regression}.test.mjs minimal/park_readiness.test.mjs minimal/park_admission_fixture.test.mjs minimal/park_operation_guard.test.mjs minimal/course_authority_guard.test.mjs minimal/test_qualification_terminal_drain.mjs minimal/test_g4_terminal_drain.mjs minimal/test_capture_course_grants.mjs minimal/test_terminal_receipt_closure.mjs 2>&1 | tee "$run_dir/node.log"
node_status=${PIPESTATUS[0]}
set -e
if ((python_status || node_status)); then echo "Checks failed: Python=$python_status Node=$node_status" >&2; exit 1; fi
