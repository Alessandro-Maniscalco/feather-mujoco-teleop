# Feather Quest teleoperation

For the Quest build with the Linear 4310 grippers and 1:1 wrist movement, follow the [computer setup guide](docs/QUEST_4310_SETUP.md).

```sh
bash run-sim.sh
```

The default starts a finite local MuJoCo preview in Disabled mode. Use `--latency-profile wan-mujoco-v2` for the WAN timing profile. [Measured replay setup](tools/wan-replay/README.md) adds the loopback replay route and uses the separately retained measurement bundle.

[Feather Edge](feather-edge/README.md) contains the earlier Jetson SDK adapter, Unity operator sources, and LiveKit session services. The current Quest browser controls the simulator. The physical Feather path still requires matching hardware inputs, integration and on-robot validation.

**Goal:** Give developers a source-only starting point for Feather MuJoCo teleoperation.

This export is prepared for a **private GitHub source-only handoff**. It contains simulation source, browser code, profiles and development tests. Robot model/collision assets, generated binaries, private recordings and historical fixtures stay external. The SO101 hardware owner is not included. The simulation starts disabled; sampled modeled collisions and local Hold do not guarantee collision-free motion or braking. Historical qualifications remain bound to their original artifacts. Software Stop depends on owner scheduling and is not a hardware emergency stop.

[How it works](docs/HOW_IT_WORKS.md) explains the controls, local authority, collision monitoring and timing.

[Release verification](RELEASE.md) records the tested implementation, measured local course and remaining operational scope.

[Context](CONTEXT.md), [status](STATUS.md), the [orchestrator prompt](orchestrator-prompt.md), [worker prompt](sub-agent-prompt.md) and [assignment log](sub-agents.md) provide a portable starting point for coordinating further work. The original private orchestration history is not included.

## Start without robot assets

From the repository root, the receipt-collection tests need Node.js and no installed project dependencies or assets:

```sh
node --test minimal/test_qualification_terminal_drain.mjs
```

These use a simulated socket and do not establish a live control route. See [TESTS.md](TESTS.md) for additional focused checks and their prerequisites; some historical tests explicitly skip or require omitted private inputs.

After the setup below, run `bash run-current-tests.sh` for the supported development selection. Logs and generated test output go to a fresh temporary directory. Qualification and wearer checks remain separate.

## Run the MuJoCo developer smoke

On Linux, obtain the exact external model and collision files through an authorized route. Their required SHA-256 values are in [external-assets.json](neck-follow/candidate/profiles/external-assets.json). Install Python 3.12, `uv`, a C/C++ compiler and Node.js. From the repository root:

```sh
UV_PROJECT_ENVIRONMENT="$PWD/.venv" uv sync --project neck-follow/candidate --frozen --python 3.12 --extra test --extra avc
npm --prefix neck-follow/candidate/operator/preview ci --omit=dev --ignore-scripts
.venv/bin/python bootstrap_assets.py --model-root /path/to/carm --collision-profile /path/to/collision_parts.json
PYTHONPATH="$PWD/neck-follow/candidate/src" .venv/bin/python -c "from teleop_v2.distance_batch import build; build()"
.venv/bin/python -c "import sys; sys.path.insert(0,'minimal'); from native_driver.sdk import build; build()"
TELEOP_MINIMAL_TEST_CANDIDATE="$PWD/neck-follow/candidate" .venv/bin/python -m pytest -q minimal/test_refusal_resume.py
.venv/bin/python -B minimal/run.py --seconds 6 --output /tmp/teleop-smoke-new
```

The bootstrap checks all 32 asset hashes and writes an ignored local manifest with absolute paths; it refuses a different existing manifest. The smoke uses synthetic input and needs a new output directory each run. It does not establish usable Quest, WAN or physical operation.

To check the finite disabled preview, also install FFmpeg and `livekit-server`, provide a working user systemd manager and EGL, then run:

```sh
MUJOCO_GL=egl .venv/bin/python -B minimal/preview.py --seconds 10 --output /tmp/teleop-preview-new
```

The output directory must not exist. The launcher passes PATH to its owned systemd service; use a trusted `livekit-server`. The preview defaults to `local-v1`. For the separate experimental simulation profile with a 500 ms original-input lifetime, add `--latency-profile wan-mujoco-v2` to the preview command. This opt-in permits up to 100 ms more pursuit after input silence than WAN v1; it does not establish actual WAN, Quest or physical operation. The browser bundle must match the owner: reset-blocker feedback uses `operator-feedback-v3`, which v1/v2-only clients cannot consume. The ordinary unrecorded preview can rebuild a fresh disarmed session on document rejoin; attended and qualification modes require a restart. Fresh Enable, calibration and grabs are required after reconnect.

New qualification recordings pin the included requirements, decision index and historical digest catalog, plus the loaded assets and configuration. Their v2 manifest does not include or reproduce the historical decision contents. Older recordings retain their original v1 provenance and may need the 16 private decision files to replay; authorized readers can restore those exact inputs with `.venv/bin/python bootstrap_decisions.py --archive /path/to/qualification-recording-decisions-20261028.tar.xz`. A new recording or restored archive does not qualify this copy.

## Release boundary

[STRUCTURE.md](STRUCTURE.md) maps the current execution path; [REQUIREMENTS_and_SPECS.md](REQUIREMENTS_and_SPECS.md) describes intended behavior. Historical references in [docs/DECISIONS_INDEX.md](docs/DECISIONS_INDEX.md) point to private archives, not release evidence. Some source and tests retain historical absolute paths. [FILE_MANIFEST.json](FILE_MANIFEST.json) inventories prospective files and is not an approval.

Before sharing, review the final actual file set and any Git history for recorded data, secrets and paths; establish authority to share the included source with intended recipients and provider; and document applicable third-party notices. Establish separate provenance, permission and an acquisition route for the pinned model and collision assets. No project-wide license has been selected. [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) lists direct dependency metadata. Keep omitted recordings and private fixtures private unless separately cleared.
