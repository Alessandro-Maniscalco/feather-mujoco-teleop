# Focused development checks

**Goal:** Run the smallest relevant MuJoCo-only checks before broader qualification.

The user-selected [no-account WAN evaluation](docs/MEASURED_WAN_REPLAY_20261028.md) uses all768retained TCP values at declared25ms cadence plus204ms asymmetric stress, actual bidirectional browser/RGB traffic and focused disconnect/fresh recovery. Report applied sample coverage and original-clock software response; no geographic/IP-loss/optical claim. Preserve acceptedG2/G4 and old failure verdicts. The moving-Stop precondition uses complete samples strictly before native receipt, excluding already-braking rows; focused boundary/stale/missing-sample tests are in `minimal/test_reader_pre_stop_motion.py`. Current source and admission are bound by the final result, not merely this test selection.

After the setup in [README.md](README.md), run the current-path development selection with:

```sh
bash run-current-tests.sh
```

The command runs the Python cases in `CURRENT_TESTS.txt` and the documented browser wire and reset checks, retaining logs and per-run outputs in a fresh temporary directory. It uses synthetic input and reports skipped historical preimage, course, torso, recorded Enable-handoff, original-feedback and V7 ACK replays; missing originals are not passes, and malformed supplied fixtures remain errors. This subset does not establish G0/G1, actual Quest, WAN, physical behavior or acceptance timing. Other historical tests remain in the source tree and may require omitted inputs.

Post-G2 qualification-tool regressions cover atomic acquisition of two current grant anchors within the existing four-second deadline, the running interpreter and its pinned identity, and original grab-request metadata. They do not change operator controls or admit a delayed route or endurance run. The complete historical null-authority reproduction remains in private failure evidence. Terminal receipt tests distinguish locally retired pending entries from actual acknowledgements and require a completed receipt request before collection finishes. Late receipts retain their original bytes and times; collection grants no motion authority.

The prospective [G4 timing scope](docs/G4_TIMING_SCOPE_20261028.md) has independent checks for explicit selection, legacy behavior, rejected unknown policies, complete-original supported p99, and unchanged local maxima. Native-output invariants check all 20 interval records, original timestamps and immutable retained measurements after the native buffer is reused. These checks support integration. The selected post-G2 G4 is complete under the user-directed [segmented storage-recovery policy](docs/G4_SEGMENTED_RESUME_DECISION_20261028.md): 177 retained plus 63 fresh windows, with independently verified composition and 44/44 suffix checks. Original failed runs remain unchanged. The one-off recovery harness and original receipts stay private; the source export keeps the ordinary full-campaign tools. Documentation-only finalization does not require another simulation.

After the asset and native-backend setup in [README.md](README.md):

```sh
export TELEOP_MINIMAL_TEST_CANDIDATE="$PWD/neck-follow/candidate"
.venv/bin/python -m pytest -q minimal/test_portable_launch.py minimal/test_refusal_resume.py \
  minimal/test_collision.py::test_real_interarm_collision_is_in_checked_pairs \
  minimal/test_collision.py::test_checker_failure_preserves_stop_and_rejects_enable_and_park \
  minimal/test_collision_recovery.py::test_collision_stop_reset_then_fresh_y_grab_and_clear_release
.venv/bin/python -B minimal/run.py --seconds 6 --output /tmp/teleop-smoke-new
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 .venv/bin/python -B minimal/check.py --test-file test_portable_enable.py
.venv/bin/python -m pytest -q test_bootstrap_decisions.py
PYTHONPATH="$PWD/minimal:$PWD/neck-follow/candidate/src:$PWD/neck-follow/candidate/tools" \
  .venv/bin/python -m pytest -q minimal/test_fault_probe_regression.py minimal/test_browser_rejoin.py
PYTHONPATH="$PWD/minimal:$PWD/neck-follow/candidate/src:$PWD/neck-follow/candidate/tools" \
  .venv/bin/python -m pytest -q minimal/test_modeled_collision_continuation.py minimal/test_modeled_interarm_continuation.py
```

The first group includes launch-path checks and five collision/refusal cases, including both arm sides. It is not a complete safety or timing suite. The second runs real MuJoCo motion with synthetic input. Use a new output directory on each run. Full gate evidence belongs to the original private workspace; the staged copy is not covered by the historical pass.

The source-bound reset blocker checks use a synthetic owner packet and no
plant or running service. Set `RESET_PACKET` to a new absolute output path:

```sh
export RESET_PACKET=/tmp/teleop-reset-v3-new.json
PYTHONPATH="$PWD/minimal:$PWD/neck-follow/candidate/src:$PWD/neck-follow/candidate/tools:$PWD/neck-follow/candidate/tests" \
  TELEOP_RESET_PACKET_OUTPUT="$RESET_PACKET" .venv/bin/python -m pytest -q \
  minimal/test_reset_blocker_feedback.py minimal/test_reset_fences.py
TELEOP_RESET_PACKET="$RESET_PACKET" node --test \
  neck-follow/candidate/operator/camera/test/reset-report.test.mjs \
  neck-follow/candidate/operator/camera/test/reset-producer-roundtrip.test.mjs
```

The producer refuses to overwrite an existing packet. The round-trip test
explicitly skips if no packet is provided; these checks do not establish a live
browser, Quest, transport, hardware or timing result.

The portable Enable checks use a real geometry worker to check fresh Enable after both an injected disabled-state collision-coverage latch and a naturally aged initial observation. The final two commands check the synthetic fault fixture, rejoin authority fences and modeled-collision target refusal followed by a fresh valid target. The inter-arm owner test uses a saved synthetic observation, not an executed trajectory. A desktop browser smoke is available as `node minimal/browser_smoke.mjs http://127.0.0.1:17890/` while a finite preview is running. Install Playwright with `npm --prefix neck-follow/candidate/operator/preview ci --include=dev --ignore-scripts` and install its Chromium, or set `TELEOP_CHROMIUM_EXECUTABLE` to an existing compatible browser. The smoke never enters XR or sends controller input. Rejoin coverage and its scope are described in the README; the new session starts disarmed.

The direct-stick torso expiry case in `minimal/test_runtime.py` checks that the
old pursuit ends without renewing its deadline and that a fresh ordered sample
can resume under the same authority. The native wrapper also requires an
explicit `NATIVE_TEST_OUTPUT` path.

The independent torso vector-demand checks can run without the private torso
recording:

```sh
PYTHONPATH="$PWD/minimal:$PWD/neck-follow/candidate/src:$PWD/neck-follow/candidate/tools" \
  .venv/bin/python -m pytest -q -rs minimal/test_g4_torso.py
```

Without `minimal/g4_torso_fixture.json`, five independent cases run and the
historical cases are explicitly skipped. With that original fixture supplied,
the saved-capture checks run against it; malformed fixture data remains an error.
The independent checks do not replace historical replay or qualify a run.
Selected collision-clock and G4 reader cases use four private historical
fixtures. When a fixture is absent, only the cases needing it explicitly skip;
independently constructed cases can still run. Malformed supplied fixtures remain
errors, and other missing dependencies may still prevent a test from running.
These checks do not replace historical qualification:

```sh
PYTHONPATH="$PWD/minimal:$PWD/neck-follow/candidate/src:$PWD/neck-follow/candidate/tools" \
  TELEOP_MINIMAL_TEST_CANDIDATE="$PWD/neck-follow/candidate" \
  .venv/bin/python -m pytest -q minimal/test_collision_poll_clock.py \
  minimal/test_read_g4_campaign.py::OriginalDrawTests \
  minimal/test_read_g4_campaign.py::CurrentCollisionGateTests \
  minimal/test_read_g4_campaign.py::NumericFlagTypeTests \
  minimal/test_read_g4_campaign.py::EnableTransitionCollisionJoinTests
```

Other modules, including `minimal/test_g4_startup.py`, still require omitted
historical inputs.

The reconnect-health checks exercise a separate rejoin fence, independent faults, Stop precedence and fresh release-time checks. Run `minimal/test_rejoin_health_cause.py` and `minimal/test_browser_rejoin.py` with the same Python path and candidate setting above; their focused results do not establish timing or Quest behavior.

The owned-control suite also needs `TELEOP_NODE` set to the installed Node
executable and the synthetic control-wire fixture generated as shown below.
Its local gateway test binds an ephemeral loopback port. An explicitly fabricated
ACK is validated before the test substitutes its live ACK. The original V7 ACK
remains private; its exact replay is skipped only when the original is absent.
The stream ACK tests also need the owner-polynomial helper built once for the
current checkout and interpreter:

```sh
PYTHONPATH="$PWD/neck-follow/candidate/src" \
  .venv/bin/python -m teleop_v2.owner_polynomial --build
```

The builder refuses to overwrite an existing artifact; retain a valid prior
build rather than running the command again.

Some copied historical tests depend on intentionally omitted fixtures or machine-specific paths. Do not claim that all tests pass in a clean clone until those dependencies have been reviewed and supplied or replaced.

`minimal/test_collision_coverage120.py` runs its independent coverage checks
without the private fixtures. It skips the exact historical V17 replay when its
fixture is absent; the midcycle reader uses synthetic input in that case. With
the original fixtures present, both checks use the historical inputs.

The 32-second course runner `minimal/route_qualification.py run` accepts explicit
`--python`, `--node`, `--candidate`, `--minimal`, `--proxy`, and
`--proxy-auditor` paths. Set `TELEOP_PLAYWRIGHT_MODULE` to the selected
Playwright `index.mjs` and `TELEOP_CHROMIUM` to the selected browser executable;
otherwise its browser script uses historical host paths. The reviewed proxy and
auditor default to `minimal/route_helpers/`; `--proxy` and `--proxy-auditor` also
override them in `minimal/cold_endurance.py run --kind repeat`. Their included
bytes match the historical reviewed hashes; including them does not transfer
qualification. Supply all other required run arguments independently. These
selections do not bind the complete browser dependency identity.
`minimal/test_route_cleanup_independence.py` and `minimal/test_g4_cleanup_readback.py`
check mocked success and failure, including separate cleanup-readback evidence;
they do not exercise live process cleanup.

`PYTHONPATH="$PWD/minimal" .venv/bin/python -m unittest -v test_startup_pose test_startup_identity`
checks the first recorded arm/head pose and disabled support against the selected
park tolerance, and the single-course physics session. It reports owner readiness
timing but does not establish display startup or a current-source course pass.
Run `minimal/test_startup_display.py` and `minimal/test_route_retention.py` with
the Python path above for display-original joins, the pre-launch receipt and
retention failure checks. Set `TELEOP_HISTORICAL_COURSE` to a retained course to
also run the historical unjoinable-frame check; without it that case skips.
The route selects the existing 256/128 MiB owner recording profile; its browser
recording has a separate 128 MiB raw cap. `minimal/test_browser_cap.py` exercises
the cap and retained partial evidence on overflow without a live browser service.

For a prospective G4 setup, `TELEOP_G4_NODE` and `TELEOP_G4_THREE_VENDOR`
may select absolute paths for Node and the Three.js directory. The runner
binds and rechecks the selected bytes; these overrides do not supply the other
private inputs or transfer an earlier qualification. `minimal/test_g4_storage_report.py`
checks the three retention profiles and their capacity boundaries with mocked
cold data; it does not run a campaign.

The recording and admission-integrity checks run without the 16 private historical decisions:

```sh
.venv/bin/python -m pytest -q -p no:cacheprovider minimal/test_records.py \
  neck-follow/candidate/tests/test_admission_integrity.py
```

New v2 recording manifests pin the consolidated requirements, historical digest catalog, loaded configuration and model assets. Historical v1 receipts retain their original file dependencies; v2 does not reproduce those private documents or transfer their qualification. These checks do not run a complete recorded course.

To generate synthetic control-wire input locally for selected browser tests, after
installing the Python dependencies above, run:

```sh
.venv/bin/python -B neck-follow/candidate/operator/camera/test/make-control-wire-fixtures.py \
  neck-follow/candidate neck-follow/candidate/operator/camera/test/control-wire-fixtures.json
node --test neck-follow/candidate/operator/camera/test/{rgb-lifecycle,control-client,control-wire,compact-intent-wire,control-http,control-http-capacity,cloud-transport,cloud-pending-body-budget}.test.mjs
```

In a clean checkout the output does not exist. The generator refuses to overwrite
an existing fixture; retain it or use a fresh checkout rather than replacing it.
These checks use fabricated
protocol values and mock image decoding; they do not replace historical replay,
full browser coverage, or qualification. Other tests still need omitted fixtures.

`neck-follow/candidate/tests/test_owned_control.py` includes synthetic retired
session/clock and mixed-window ingress checks; these do not replace a live route.

`minimal/test_native_constructor_cleanup.py` injects native-constructor failures
and checks ownership cleanup; it does not establish Enable transaction safety.

Owner cleanup and preview receipt checks use the staged candidate and a writable
private output directory:

```sh
mkdir -p /tmp/teleop-native-test-output
PYTHONPATH="$PWD/minimal:$PWD/neck-follow/candidate/src:$PWD/neck-follow/candidate/tools:$PWD/neck-follow/candidate/tests" \
  TELEOP_MINIMAL_TEST_CANDIDATE="$PWD/neck-follow/candidate" \
  NATIVE_TEST_OUTPUT=/tmp/teleop-native-test-output \
  .venv/bin/python -m pytest -q -rs minimal/test_owner_cleanup_independent.py \
  minimal/test_owner_cleanup_interrupt.py minimal/test_preview_inprogress_receipt.py \
  minimal/test_preview_partial_startup.py minimal/test_native_constructor_cleanup.py minimal/test_native_finish.py
```

Two original-failure reproductions skip without their private preimage. These
checks do not qualify Enable, Stop timing, or clean shutdown of forced children.

The transaction regressions require the configured virtualenv, verified external
model assets and built native driver. They use synthetic local input:

```sh
TELEOP_MINIMAL_TEST_CANDIDATE="$PWD/neck-follow/candidate" \
PYTHONPATH=neck-follow/candidate/src:neck-follow/candidate/tools:minimal \
  .venv/bin/python -m pytest -q -p no:cacheprovider \
  minimal/test_transaction_{rearm,final,commit,prepare,constructor_receipt,recovery_interrupt}.py \
  minimal/test_native_constructor_cleanup.py \
  minimal/test_collision_recovery.py::test_normal_clear_enable_does_not_enter_override \
  minimal/test_collision_recovery.py::test_normal_enabled_fresh_y_then_grab_enters_override \
  minimal/test_collision_recovery.py::test_collision_stop_reset_then_fresh_y_grab_and_clear_release \
  minimal/test_collision_recovery.py::test_moving_collision_recovery_keeps_current_native_and_reference_state \
  minimal/test_collision_recovery.py::test_failed_native_recovery_clear_fences_provisional_grab_and_enable
```

These checks do not establish live 65 ms Stop recognition, terminal draining,
physical braking, Quest operation or G1 qualification.

The rejoin Stop regressions check first and repeated authenticated Stops during
disarmed rejoin, with synthetic readiness inputs and a MuJoCo owner at rest:

```sh
TELEOP_MINIMAL_TEST_CANDIDATE="$PWD/neck-follow/candidate" \
PYTHONPATH="$PWD/minimal:$PWD/neck-follow/candidate/src:$PWD/neck-follow/candidate/tools:$PWD/neck-follow/candidate/tests" \
  .venv/bin/python -m pytest -q -p no:cacheprovider \
  minimal/test_rejoin_health_cause.py minimal/test_rejoin_redundant_stop.py \
  minimal/test_browser_rejoin.py minimal/test_rejoin_mujoco_stop.py
```

These checks do not establish the live browser, SessionData, timing or G1 result.

The qualification-only terminal ACK collection checks run without an owner:

```sh
node --test minimal/test_qualification_terminal_drain.mjs
```

They use a simulated socket and do not prove receipt through a live route.
