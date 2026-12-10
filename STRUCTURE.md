# Source map

**Goal:** Find the current MuJoCo preview and its supporting code without treating historical tests as the running controller.

| Location | Purpose |
| --- | --- |
| `minimal/preview.py`, `minimal/attended.py` | Finite preview and owned service launch; starts disabled. |
| `run-sim.sh` | Starts a local 4310 preview using the prepared model. |
| `tools/wan-replay/` | Loopback bridge for the exact retained Manila–California trace. |
| `feather-edge/` | Earlier robot SDK, Unity operator, schemas and cloud session code. |
| `minimal/runtime.py`, `minimal/native_driver/` | Simulation owner, motion and sampled-collision handling, and native execution. |
| `minimal/route_qualification.py`, `minimal/route_helpers/` | Local impaired-link qualification and its reviewed proxy/readback sources. |
| `neck-follow/candidate/src/teleop_v2/` | Shared model, control, media, process-lifetime and numerical components. This also contains older alternative implementations. |
| `neck-follow/candidate/tools/` | Browser, rendering, transport and owned-process adapters. |
| `neck-follow/candidate/operator/camera/` | Active browser camera view and controls. |
| `neck-follow/candidate/profiles/` | Selected configuration and local generated asset manifest. Robot geometry and collision assets are external. |
| `minimal/test_*.py`, `neck-follow/candidate/tests/` | Development and historical tests; some need omitted fixtures. See [TESTS.md](TESTS.md). |
| `operator-app/` | Recording helper used by the current path and historical body application files still used by tests. Standalone historical probes and audit scripts remain in the original project. |
| `docs/` | Staged decisions, lessons and an index to private historical references. |
| `bootstrap_decisions.py`, `qualification-decisions.json` | Historical decision digest catalog and optional exact v1 replay inputs; new v2 recordings use the included contract. |

The preview is simulation-only. A source folder or old test does not establish that its alternate controller is active or qualified. Some historical helpers and fixtures remain until their dynamic dependencies and replacement coverage are checked; absence from this map is not evidence that a file is safe to delete. The original workspace and its evidence are separate from this export.
