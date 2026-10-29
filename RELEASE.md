# Private MuJoCo source candidate

**Goal:** State what this candidate implements and what its simulation evidence establishes. Final recursive source review and root admission are pending.

Executing controls are bound to `9e34435`; `41a7d96` adds qualification-only post-release readiness, exact 64-bit decoding and relocated-helper bindings. Later metadata does not imply a new executing test. This source-only Linux handoff excludes robot assets, recordings, environments, native binaries and private historical fixtures. Follow [setup](README.md), [structure](STRUCTURE.md) and [development checks](TESTS.md).

## Current follow-up

Confirmed fixes address stale positive recovery ACKs, delayed authenticated Stop, clear-geometry Enable, IK completion-versus-poll timing, original input health handoffs and retained per-profile lifetimes. No additional executing smoother, command queue or motion-safety certificate was added. [Decisions](docs/OPUS_REVIEW_DECISIONS_20261029.md) explain the exact behavior and tradeoffs.

`local-v1` remains the default 200 ms input profile. `wan-mujoco-v1` retains 400 ms; the explicit `wan-mujoco-v2` simulation profile uses 500 ms. The latter permits 100 ms more pursuit after input silence; it adds no intentional steady-state command delay. Held-Y remains 200 ms and is not qualified for WAN collision escape. Local feedback 250 ms, native received-Stop 65 ms, sampled collision coverage 120 ms, numerical limits and finite 20 s park remain.

One fresh WAN v2 measured maximum 204 ms RTT replay with assumed 80/20 outbound/return split completed 32 s of simultaneous arm/head/base/torso motion, park and moving Stop. Its 101 applicable normal checks passed. Separate original-data readers and scoped input/cut/fresh-session recovery composition retain their raw verdicts and provenance.

| Observation | Measured |
| --- | --- |
| Left/right wrist excursion | 1.038 / 1.042 m |
| Peak wrist speed | About 0.636 m/s |
| Supported owner work p99/max | 41.093 / 50.426 ms |
| Maximum owner start spacing | 50.439 ms |
| Original native Stop→first latch, normal/input/fresh | 2.045 / 25.971 / 38.165 ms |
| Input→completed software-draw wrist fit | 517 / 519 ms |
| Low-speed eligible fraction; longest dip | 13.44 / 13.98%; 86.98 ms |

The WAN continuity allowance is15% / 250 ms; local 3% is unchanged. The software-draw numbers are descriptive trajectory fits, not per-event latency or optical scanout. Retained public TCP probes have mean 185.992 ms, p50 184 ms, p95/p99 200 / 201 ms; this baseline is separate from application response. Assumed cadence, directional split and capacity are not geographic loaded-video measurements. The full 768-sample and opposite-asymmetry replays remain earlier source-bound evidence on `c710d06`, not fresh passes of this candidate.

The revised S12 rule permits only exactly accounted pre-transport refusal of replaceable head/body/presentation updates and redundant physical-state heartbeats. Every new edge and accepted action/ACK stays strictly accounted. A refused refresh can be the final update: the last admitted reference then remains subject to its original expiry or a later Stop; delivery is not implied. The normal strict report stays Incomplete, with a separate policy-specific original-data result. Input 500 ms expiry was actually exercised; the owned connection cut retains 11 unknown ACK deliveries. A fresh owner/session positively refused the exact old grab before fresh Enable/acquisition. Recovery motion uses the previously selected 482.787 ms simultaneous episode with 0.0860 rad head excursion; its old cleanup-instant false result remains.

Earlier integrated tests and later focused groups are reused by exact affected dependencies; overlapping groups are not summed. Historical missing fixtures/skips are explicit. Current records do not establish comprehensive fresh coverage of every historical gate. Private originals, failed runs, reader versions and exact source/build manifests remain external to this repository.

## Preserved qualification and operational boundary

The user accepted G2 on `9438715`; it will not be requested again. The prior segmented G4 on `5d8dedc` retains 177 + 63 windows / 7,200 moving seconds and its original scope, without a combined two-hour p99 or uninterrupted leak claim. Neither admission is blanket-transferred across this follow-up's executing changes. Their published source-only handoffs and original failed evidence remain preserved.

This is MuJoCo software, not physical commissioning. Sampled collision detection may miss collisions between observations; no collision-free trajectory or guaranteed stopping distance is claimed. Actual geographic video-loaded/IP-loss, optical latency, WAN held-Y recovery and physical Feather operation are outside this result. Recipients require authorized external assets; hashes do not grant access or redistribution rights. [Notices](THIRD_PARTY_NOTICES.md) retain the source-only boundary.
