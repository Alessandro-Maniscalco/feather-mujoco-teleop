# Run Feather with the Linear 4310 grippers

**Goal:** Run the MuJoCo preview with the same grippers, 1:1 wrist travel and engaged controller dot used on the Quest.

The simulation owner requires Ubuntu Linux with the `6.8.0-147-generic` kernel and its matching headers, a user systemd session and EGL. A Mac can forward the Quest USB connection to dcf-lab over SSH. The source branch requires the separate model-input archive from the existing dcf-lab account.

If the model and environment are already prepared, run `bash run-sim.sh` from the checkout for a two-minute local preview. Use `bash run-sim.sh --attended --seconds 1800` for the recorded attended launch when that output filesystem has at least 8 GiB plus 64 MiB free. Each run starts Disabled. Pass `--latency-profile wan-mujoco-v2` to exercise that timing profile, or follow the [measured replay guide](../tools/wan-replay/README.md) to add the recorded delay trace.

## Use the lab replay from a Mac

Connect the Quest to the Mac and accept USB debugging. With Android platform-tools installed, start the prepared lab preview and tunnel in one terminal:

```bash
ssh -t -o ExitOnForwardFailure=yes -L 127.0.0.1:17890:127.0.0.1:17892 \
  user@dcf-lab '~/.local/state/feather-quest/run-4310-replay.sh'
```

Use your usual dcf-lab SSH login. Once the preview reports that it starts disabled, follow **Connect the Quest** below from another terminal without starting a second tunnel. Keep the SSH session open while wearing the headset.

## Prepare the Linux owner

Install Python 3.12, `uv`, Node.js, a C/C++ compiler, FFmpeg and `livekit-server`. Put `livekit-server` on the PATH used to launch the preview. Clone this private repository and switch to `codex/feather-4310-quest`.

Place the model-input archive in the checkout. To copy it from dcf-lab, substitute your usual SSH login for `<lab-ssh>`:

```bash
scp '<lab-ssh>:~/.local/state/feather-quest/feather-4310-model-inputs-20261202.tar.gz' .
tar -xzf feather-4310-model-inputs-20261202.tar.gz

UV_PROJECT_ENVIRONMENT="$PWD/.venv" uv sync --project neck-follow/candidate --frozen --python 3.12 --extra test --extra avc
npm --prefix neck-follow/candidate/operator/preview ci --omit=dev --ignore-scripts
.venv/bin/python bootstrap_assets.py --model-root feather-4310-model-inputs/carm --collision-profile feather-4310-model-inputs/collision_parts.json
.venv/bin/python -B minimal/build_feather_grippers.py neck-follow/candidate feather-4310-model-inputs/tools local-model
PYTHONPATH="$PWD/neck-follow/candidate/src" .venv/bin/python -c 'from teleop_v2.distance_batch import build; print(build()["path"])'
.venv/bin/python -c 'import sys; sys.path.insert(0,"minimal"); from native_driver.sdk import build; build()'
bash run-current-tests.sh --preflight
```

The model generation commands are for a fresh checkout. They produce paths specific to that checkout. The archive SHA-256 is `efa697a78751035415f71b85df88bfe37b984a23301a5194abcae5a66d6b1db0`.

Start a 30-minute preview from the checkout. Use a fresh output directory for each run and keep this terminal open:

```bash
MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
.venv/bin/python -B minimal/preview.py --attended --seconds 1800 \
  --configuration "$PWD/local-model/configuration.json" \
  --output "${TMPDIR:-/tmp}/feather-4310-$(date +%Y%m%d-%H%M%S)"
```

This command uses the local transport profile. The Manila–California delay replay used for the lab Quest session is a separate lab setup.

## Connect the Quest

On the machine where the Quest is plugged in, install Android platform-tools. Connect the Quest with Developer Mode enabled and accept USB debugging.

If the Quest is plugged into a Mac and the owner is running on dcf-lab, open this tunnel on the Mac and leave it running:

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:17890:127.0.0.1:17890 user@dcf-lab
```

Use your usual dcf-lab SSH login. If dcf-lab is already running the lab's Manila–California replay session, use `17892` for the last port in the SSH command to keep the replay in the path.

In a terminal on the machine connected to the Quest:

```bash
adb devices -l
adb reverse --no-rebind tcp:17890 tcp:17890
adb shell am start -a android.intent.action.VIEW -d http://localhost:17890/ -p com.oculus.browser
```

Select **Enter VR**, then press **Y** when prompted. The side grips engage the wrists. The index triggers control the jaw opening. After the session ends, remove its USB forwarding with `adb reverse --remove tcp:17890`.

The browser checks run without a headset or model with `bash run-current-tests.sh --browser-core`. The live Quest verification for this build was performed on dcf-lab with the headset attached directly.
