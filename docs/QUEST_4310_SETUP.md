# Run Feather with the Linear 4310 grippers

**Goal:** Run the MuJoCo preview with Linear 4310 grippers and stereo-registered wrist tracking on the Quest.

The unrecorded simulation preview runs on Apple Silicon macOS or Ubuntu Linux. Attended recording and qualification require Ubuntu Linux with the `6.8.0-147-generic` kernel and its matching headers, a user systemd session and EGL. Obtain the pinned model-input archive from an authorized copy available to the operator.

If the environment is ready, `bash run-sim.sh` starts a two-minute USB or desktop preview. Each run starts Disabled. To exercise a longer unrecorded session and allow a new browser document to rejoin, add `--network-rejoin --seconds 1800`. For a recorded attended launch with at least 8 GiB plus 64 MiB free, use `--attended --seconds 1800`. The [measured replay guide](../tools/wan-replay/README.md) covers the saved delay trace.

## Prepare and run on Apple Silicon

Install the Xcode command line tools and the Homebrew dependencies, then use the
same model-input archive as the Linux setup.

```bash
xcode-select --install
brew install uv node ffmpeg livekit
./setup-macos.sh /path/to/feather-4310-model-inputs-20261202.tar.gz
./run-sim.sh --network-rejoin --seconds 1800
```

The setup verifies the archive, builds the native extensions and generates the
Linear 4310 model alongside the base model. For a checkout set up with an older
generator, move `local-model` and `neck-follow/candidate/profiles/model-manifest.json`
to a private backup directory before rerunning setup. The newer generator keeps
the base manifest and writes a separate one under `local-model`.

After updating an already configured checkout, rebuild the native driver
when its source changed.

```bash
.venv/bin/python -c 'import sys; sys.path.insert(0, "minimal"); from native_driver.sdk import build; build()'
```

For USB, leave the preview in its terminal and follow [Connect the Quest](#connect-the-quest)
with Android SDK Platform-Tools installed. The native preview also accepts the
direct Wi-Fi configuration below.

Across the native MuJoCo previews, the torso lift accepts measured speeds up
to 180 mm/s. This gives floor-contact reactions more room than the former
30 mm/s cap. The lift command is capped at 20 mm/s.

Small physics overruns at the end of a joint's travel settle against the
hard stop. You can move back from the limit without re-enabling. If the
preview displays **Fault** and the controller link is live, hold **Y** for
three seconds to restart the scene. Release Y and press it once to enable
the fresh scene.

## Same Wi-Fi

Put the Quest and the sim computer on the same network. Pick the sim computer's active private IPv4 address. Use a TLS certificate for the hostname or IP the Quest will open. Its certificate chain must be trusted by Quest Browser for immersive WebXR.

Create a private `0600` JSON file outside the checkout with `address` (private IPv4 to bind), `hostname` (the certificate name or IP), `certificate` (certificate chain path), `key` (TLS key path), and `code` (64 lowercase hex characters from `openssl rand -hex 32`). TLS file paths can be relative to that JSON file. Open trusted HTTPS directly on port `17890`. Use a fresh code for each preview. Start the owner with the file path:

```bash
./run-sim.sh --lan-tls /path/to/private/lan.json --seconds 1800
```

Open `https://HOSTNAME:17890/pair#CODE` privately in Quest Browser. Pairing grants browser access to this run. The owner uses its local LiveKit server for capture and delivers the browser stream over HTTPS on the LAN. The headset can stay unplugged once paired. After a broken connection reload the page and wait for a fresh Disabled session before pressing Y. If the network isolates devices, use USB or the LiveKit relay.

## Wi-Fi Android debugging

After the Mac has an authorized wireless ADB connection to Quest, launch a
preview with the lower-bandwidth profile for that route:

```bash
./run-sim.sh --adb-wifi --seconds 1800
adb -s HEADSET_TRANSPORT reverse --no-rebind tcp:17890 tcp:17890
adb -s HEADSET_TRANSPORT shell am start -a android.intent.action.VIEW \
    -d http://127.0.0.1:17890/ -p com.oculus.browser
```

Replace `HEADSET_TRANSPORT` with the wireless device identifier from
`adb devices -l`. Verify the reverse after unplugging or reconnecting.
This preview polls the latest 320×200 frame per eye and uses HTTP for control.
A missed video or feedback read keeps the last received evidence only within
its original deadline. If video runs late, the headset briefly dims the last
image and shows a waiting message. Frozen video supplies no control evidence.
The owner uses the existing 400 ms WAN simulation input profile. It checks
current MuJoCo collision geometry before and between native step batches, with
the same 120 ms limit on collision evidence. After a longer clock outage, the
headset requests a new disarmed session inside VR. A fresh Y press is required
once the simulator has reached rest and the new session accepts input.

## Practice picking up and passing a baton

Launch a fresh practice scene with the orange foam baton on its stand.

```bash
./run-sim.sh --adb-wifi --handoff-practice --seconds 1800
```

Enter VR and press **Y** with the grips released. Move the blue dot onto the
corresponding robot jaw center and squeeze the side grip. The orange block is
the left grasp and the yellow block is the right grasp. Raise the torso
slightly with the right stick for clearance. Use the left index trigger to
pick up the orange block. Approach the yellow block with the right jaw open,
close it, then release the left trigger and lift with the right jaw. Keep both
controllers on their own sides. If you drop the baton out of reach, a fresh
practice launch returns it to its stand.

The practice scene streams 480×300 per eye. It engages a simulated anti-slip grasp after both bare jaws touch
the baton and the corresponding trigger is squeezed. Opening the donor transfers
the hold if the receiving jaws have pinched the baton. Otherwise the baton falls under
gravity. Environment contacts still affect the physics. Directional blocking
checks robot self-collision, including the housings and forearms. It holds the
affected motion at the boundary and accepts a clear or separating command
while Enable and the grips stay active. Back away with the controller if you
encounter this boundary. The holder uses its original MuJoCo contact settings.
For a light empty-jaw touch, approach with the jaw tips facing each other
and the bodies clear. [Touch Plus tracking](FEATHER_LINEAR_4310.md#bringing-the-jaws-together)

## LiveKit Cloud

Use your LiveKit project's `wss://` URL, API key and secret in a private environment on the operator's signing computer. Keep the API secret there. The standard Linux owner environment already contains the relay dependencies. On a Mac used for the Quest relay, create a Python 3.12 environment from the checkout:

```bash
uv venv .venv --python 3.12
uv pip install --python .venv/bin/python 'livekit==1.1.20' 'livekit-api==1.2.1'
```

Use that environment's Python for the relay commands below.

1. With `LIVEKIT_URL`, `LIVEKIT_API_KEY`, and `LIVEKIT_API_SECRET` available to the signer, run `python tools/quest-livekit/relay.py issue --output /private/path/new-session`. It creates `host.json` and `operator.json` for a fresh room. The default token can start or rejoin a room for 30 minutes. Give each relay its own file over a private channel. Issue a fresh pair for a new room if the join window expires.
2. On the Linux sim computer, run `./run-sim.sh --network-rejoin --latency-profile wan-mujoco-v2 --seconds 1800`. Wait for `ready.json`, then run `python tools/quest-livekit/relay.py host --session /private/path/host.json` in the owner environment.
3. On the computer with the USB-connected Quest, run `python tools/quest-livekit/relay.py operator --session /private/path/operator.json` in the relay environment. Follow [Connect the Quest](#connect-the-quest) with its local `adb reverse` commands. The relay listens on `127.0.0.1:17890`, and both peers connect outbound to LiveKit. If both relays and the sim use the same computer, add `--port 17894` to the operator command and use port `17894` in the ADB commands and Quest URL.
4. Verify stereo video and current feedback before Enable. After a broken link, reload to get a disarmed session. Stop both relays and remove the ADB reverse after use. The remote relay forwards the original browser traffic through a room-scoped LiveKit data channel, including video, clock, ordinary control and Stop. Those lanes share the network. Owner-side deadlines still apply and can block motion when the connection degrades.

A self-hosted LiveKit server reached by trusted WSS can carry this relay over a private network using the same commands. Use your machine's own server URL and key pair when issuing the invite. Cloudflare Workers and Cloud Run are unnecessary for the relay.

## Use the Linux owner from a MacBook over USB

Clone or update branch `codex/feather-unified` on the MacBook. Install Android platform-tools, plug in the Quest, and accept USB debugging. Use an authorized SSH connection to the Linux sim computer, with the same source revision checked out on both computers. On a prepared dcf-lab host, a single SSH command starts the sim and carries its loopback browser connection to the MacBook:

```bash
ssh -t -o ExitOnForwardFailure=yes -L 127.0.0.1:17890:127.0.0.1:17890 user@dcf-lab \
  'cd ~/feather-quest && ./run-sim.sh --network-rejoin --headset-ipd 0.05796 --seconds 1800'
```

Use your authorized login and the headset's measured eye separation. `0.05796` is the measurement used for Alessandro's Quest 3S on the 5080. Keep SSH open and run only the local ADB steps under [Connect the Quest](#connect-the-quest). Verify advancing video and fresh control feedback from the visible Quest tab with control Disabled. The Mac runs the USB and SSH connection. MuJoCo and the private model inputs stay on the Linux host.

## Use the lab replay from a Mac

Connect the Quest to the Mac and accept USB debugging. With Android platform-tools installed, start the prepared lab preview and tunnel in one terminal:

```bash
ssh -t -o ExitOnForwardFailure=yes -L 127.0.0.1:17890:127.0.0.1:17892 \
  user@dcf-lab '~/.local/state/feather-quest/run-4310-replay.sh'
```

Use your usual dcf-lab SSH login. Once the preview reports that it starts disabled, follow **Connect the Quest** below from another terminal without starting a second tunnel. Keep the SSH session open while wearing the headset.

## Prepare the Linux owner

Install Python 3.12, `uv`, Node.js, a C/C++ compiler, FFmpeg and `livekit-server`. Put `livekit-server` on the PATH used to launch the preview. Clone the source and switch to `codex/feather-unified`.

Place your authorized model-input archive in the checkout. Verify its SHA-256 against the digest below before extracting it.

```bash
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

For a native local owner, proceed directly to the ADB commands. When the owner runs on dcf-lab, open this tunnel on the Mac and leave it running:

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

For a calibrated 2:1 simulation-to-controller scale, pass the headset's measured eye separation in metres to the preview, for example `./run-sim.sh --network-rejoin --headset-ipd 0.058`. The stereo baseline is twice that measurement.

Select **Enter VR**, then press **Y** when prompted. The side grips engage the wrists. The index triggers control the jaw opening. In a network preview, a new or resumed browser tab waits for its control connection and rejoins disarmed. Press Y again after a rejoin. After the session ends, remove its USB forwarding with `adb reverse --remove tcp:17890`.

The browser checks run without a headset or model with `bash run-current-tests.sh --browser-core`. The live Quest verification for this build was performed on dcf-lab with the headset attached directly.
