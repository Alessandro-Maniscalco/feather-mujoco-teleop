# Feather on-robot and cloud source

**Goal:** Preserve the real-robot integration and its matching operator and session source next to the current simulator.

- `ajux/` contains the Jetson-side LiveKit gateway, ZED camera and streaming pipeline, Feather SDK 0.2.0 adapter, and fake-backend tests.
- `handoff/` contains the attended commissioning utilities and profile templates. The deployed robot configuration and SDK are supplied separately.
- `operator/Unity/` contains the earlier Quest operator source and project metadata. Supply the original geometry and controller assets before building. The experimental USB-tunnel endpoint guards use loopback addresses in this export.
- `schemas/` contains the matching older operator and robot protobuf definitions.
- `server/` contains the Cloud Run session API and Cloudflare Worker broker. Their configuration and secrets are supplied separately.

Hardware handoff requires a site-specific model, calibration and ownership profile plus integration and attended validation against the actual Feather. The earlier LiveKit Cloud check validated stereo camera preview. The [current simulator and tuning](../docs/HOW_IT_WORKS.md) apply to MuJoCo.

## Direct Feather with local token issuance

After the site has the approved owner, use its existing authorized SSH access and attended commissioning procedure. Run the signer on the operator's computer with the private LiveKit environment from the [Quest setup guide](../docs/QUEST_4310_SETUP.md#livekit-cloud):

```bash
python tools/quest-livekit/relay.py issue --target feather --output /private/path/new-invites
```

Use the `wss://` endpoint of the site's dedicated LiveKit project or its LAN LiveKit server. Put `robot.json` on the robot as a private file and pass `ServiceConnection.from_invite(path)` to the existing attended `start_teleop` handoff. Put `connection.json` in the matching Unity Quest app's private files. It joins the physical room directly. Both files contain short-lived tokens. The approved robot owner and camera registration remain prerequisites, and the physical SDK owner retains motion authority. This connection option requires building the updated Unity app with its separate assets and validating it on the commissioned hardware.

## Local checks

Run the hardware source tests with a separate Python environment. The `sdk` extra and actual robot are unnecessary for the fake-backend checks.

```sh
uv venv .venv --python 3.12
uv pip install --python .venv/bin/python -e ajux pytest 'ruckig==0.19.4'
.venv/bin/python -m pytest ajux/tests
```

The CAD tests skip when their separate source mesh and URDF inputs are unavailable. Run the server checks from `server/` with Node.js 24.

```sh
npm ci --ignore-scripts
npm run build
node worker/test-preview.mts
```

For the session API, supply `LIVEKIT_URL`, `LIVEKIT_API_KEY`, `LIVEKIT_API_SECRET`, `OPERATOR_PASSWORD` and `ROBOT_CREDENTIAL` in the deployment environment. Use `server/wrangler.example.toml` as the Worker settings template. Supply operator passwords and signing keys as Worker secrets. Optional independent preview and robot projects each require their complete binding sets from `server/worker/index.ts`.
