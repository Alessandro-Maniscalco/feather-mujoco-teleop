# Developer checks

**Goal:** Run the supported development checks in a source-only checkout, with explicit prerequisites and evidence limits.

## Quick Node checks

Run the browser startup, XR input and lifecycle, owner identity, video decoding,
latency and Stop-status checks without a headset, robot assets, or Python:

```sh
bash run-current-tests.sh --browser-core
```

From the repository root, these synthetic tests require Node.js but no robot assets or installed project dependencies:

```sh
node --test minimal/test_qualification_terminal_drain.mjs \
  minimal/park_readiness.test.mjs minimal/park_admission_fixture.test.mjs \
  minimal/park_operation_guard.test.mjs minimal/course_authority_guard.test.mjs
```

They exercise receipt collection and qualification workflow guards; they do not start a browser or owner.

## Supported development selection

Complete the Linux setup in [README.md](README.md), including the pinned external model and collision assets, the Python environment, Node dependencies and native driver build. From the repository root:

```sh
bash run-current-tests.sh --preflight
bash run-current-tests.sh
```

[run-current-tests.sh](run-current-tests.sh) checks its interpreter, imports, selected test files, model manifest, native driver and browser dependency before running the Python files in [CURRENT_TESTS.txt](CURRENT_TESTS.txt) and its listed Node tests. The `--preflight` option performs setup checks only. Both commands create a fresh temporary output directory and print its path; the full run writes `python.log` and `node.log` there and returns a failure if either group fails. Set `TMPDIR` to choose the parent directory.

The full selection includes the browser core and the actual Python owner peer for wire and authority changes. Set `TELEOP_TEST_PYTHON` to an absolute path to a compatible interpreter to reuse an existing environment. The import checks still require the selected checkout's source.

Preflight also creates the ignored synthetic `neck-follow/candidate/operator/camera/test/control-wire-fixtures.json` if absent and builds the ignored owner-polynomial artifact if both build files are absent. Existing partial builds fail preflight; the builder does not overwrite existing artifacts. The script sets the required test output paths and Python module paths for this checkout. Some checks use MuJoCo and local workers or loopback sockets; the selection does not operate a robot.

Read the pytest and Node summaries, including skips. Some historical cases require private original recordings or fixtures and skip when those originals are absent; a skip is not a pass for that historical case. Malformed supplied fixtures and missing required dependencies remain errors. Other historical tests in the tree are outside this selection.

## Scope

These checks are development evidence for the checked-out source and configured dependencies. They do not by themselves establish a live Quest session, geographic WAN behavior, optical latency, physical operation or qualification. The `wan-mujoco-v2` profile is a separate explicit simulation selection; local defaults and held-Y recovery limits remain distinct. See [REQUIREMENTS_and_SPECS.md](REQUIREMENTS_and_SPECS.md) for the selected behavior and [STRUCTURE.md](STRUCTURE.md) for the execution path.

The earlier detailed guide is retained verbatim in Git at `41a7d96:TESTS.md` and in the private qualification archive. Its commands and results describe their original inputs; this checkout uses the supported selection above.
