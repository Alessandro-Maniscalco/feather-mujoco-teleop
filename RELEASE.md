# Private MuJoCo source candidate

**Goal:** State what this candidate implements and what its simulation evidence establishes. Historical WAN scope remains accepted; the new collision-Hold presentation repair is under qualification.

Executing controls are bound to `9e34435`. The first actual courses used `41a7d96`; the later full-trace/return-heavy courses use `558e5fc`. These include qualification-only post-release readiness, exact 64-bit decoding and relocated-helper bindings. `1dc2c6f` subsequently fixes that helper's loss fence and pins its in-place decoder; `b90ec19` rejects malformed sample times and treats unknown sampled health as loss. Focused tests and two retained-record replays cover this qualification-only repair; no new motion course is claimed. Later metadata does not imply a new executing test. This source-only Linux handoff excludes robot assets, recordings, environments, native binaries and private historical fixtures. Follow [setup](README.md), [structure](STRUCTURE.md) and [development checks](TESTS.md).

## Collision-Hold presentation repair

The valid held/unheld-Y collision-recovery hints previously threw before XR acquisition/rendering when controllers were tracked. A deterministic WAN replay reproduced acquisition only at500ms expiry; hiding controllers removed the failing hint. The repair admits both producer hints and separates status/interaction errors from input and rendering. It retracts presentation evidence on error before another sample and keeps owner availability failures distinct. Hold and all motion/freshness limits remain unchanged. Eleven actual-callback regression cases are included in the supported developer selection; the root affected XR group passes66cases. Optical confirmation of the reported vibration remains pending; acceptedG2 is not reopened. [Repair scope](docs/COLLISION_HOLD_VIEW_FIX_20261029.md).

The bounded recent diagnostic window now updates after optional recorder refusal/exception while retaining loss and incomplete verdicts (21focused checks). Route cleanup independently records ordinary browser/proxy termination errors and continues other owned cleanup (19focused checks); stale route-helper mocks and two display imports were also corrected. These scoped checks do not qualify newG1/G3/G4; exact final-source qualification follows the independent full-tool review. Earlier failures and original recordings remain external and unchanged.

The owner now rejects held-Y reuse across Stop/reset, session/scene revision and input-health loss while preserving fresh-grip order. Rejoin retains the selected WAN profile, and collision/probe readers reject incomplete or inconsistent coverage. Root affected checks passed61owner/reset cases,123reader cases (one unavailable historical fixture skipped),4profile/expiry cases, plus73earlierrejoin and26real-bundle checks. Groups overlap and are not summed. [Behavior and evidence scope](docs/OWNER_RECOVERY_AND_READER_FIXES_20261029.md). Formal final-source qualification remains pending.

## Current follow-up

Confirmed fixes address stale positive recovery ACKs, delayed authenticated Stop, clear-geometry Enable, IK completion-versus-poll timing, original input health handoffs and retained per-profile lifetimes. No additional executing smoother, command queue or motion-safety certificate was added. [Decisions](docs/OPUS_REVIEW_DECISIONS_20261029.md) explain the exact behavior and tradeoffs.

The qualification helper now invalidates a prior ready witness on an observed original focus/tracking loss, including a locally refused action. A delayed pre-loss ACK cannot restore it; a newer original TRUE and matching owner ACK are required. The records manifest pins the decoder actually imported by the in-place helper, including when another candidate directory is selected. Neither repair changes the controller's independent park admission.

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

The first course used the original15% continuity rule. The prospective WAN-v2 allowance is now20%, with each dip still at most250ms; local3% and WAN-v115% are unchanged. This accepts more brief slowing without changing motion. The software-draw numbers are descriptive trajectory fits, not per-event latency or optical scanout. Retained public TCP probes have mean 185.992 ms, p50 184 ms, p95/p99 200 / 201 ms; this baseline is separate from application response. Assumed cadence, directional split and capacity are not geographic loaded-video measurements. Two additional558e5fcactuals now cover the full768-value trace and204ms assumed20:80return-heavy split. Both pass all101normal checks under a separate20% original-data reassessment; the return-heavy original15%Fail remains. Native Stop recognition was12.710/24.036ms, software-draw fits479–507ms. [Current coverage, tradeoff and accounting](docs/WAN_CURRENT_COVERAGE_20261029.md) record the exact scope; no controller change or new fault campaign is implied.

The revised S12 rule permits only exactly accounted pre-transport refusal of replaceable head/body/presentation updates and redundant physical-state heartbeats. Every new edge and accepted action/ACK stays strictly accounted. A refused refresh can be the final update: the last admitted reference then remains subject to its original expiry or a later Stop; delivery is not implied. The normal strict report stays Incomplete, with a separate policy-specific original-data result. Input 500 ms expiry was actually exercised; the owned connection cut retains 11 unknown ACK deliveries. A fresh owner/session positively refused the exact old grab before fresh Enable/acquisition. Recovery motion uses the previously selected 482.787 ms simultaneous episode with 0.0860 rad head excursion; its old cleanup-instant false result remains.

Recursive reviews used Opus 5.5 with maximum effort, manual permission mode and tools disabled. Confirmed findings were reproduced and repaired; root checked conditional findings against the complete caller/guard context. Interrupted, quota-limited and no-verdict requests remain recorded as such. The final helper hardening passed 88 affected Node cases and 13 binding cases; the separate records repair passed 13 cases. Two retained-original replays verify the actual sample shape and readiness timing, without a new course. Earlier integrated tests and later focused groups are reused by exact affected dependencies; overlapping groups are not summed. Historical missing fixtures/skips are explicit. Current records do not establish comprehensive fresh coverage of every historical gate. Private originals, failed runs, reader versions and exact source/build manifests remain external to this repository.

## Preserved qualification and operational boundary

The user accepted G2 on `9438715`; it will not be requested again. The prior segmented G4 on `5d8dedc` retains 177 + 63 windows / 7,200 moving seconds and its original scope, without a combined two-hour p99 or uninterrupted leak claim. Neither admission is blanket-transferred across this follow-up's executing changes. Their published source-only handoffs and original failed evidence remain preserved.

This is MuJoCo software, not physical commissioning. Sampled collision detection may miss collisions between observations; no collision-free trajectory or guaranteed stopping distance is claimed. Actual geographic video-loaded/IP-loss, optical latency, WAN held-Y recovery and physical Feather operation are outside this result. Recipients require authorized external assets; hashes do not grant access or redistribution rights. [Notices](THIRD_PARTY_NOTICES.md) retain the source-only boundary.

The selected local ordinary transport margin is now1000ms; originalinput200ms and all other limits remain. Controlled280ms delay/late-ACK/expiry/Stop checks support prospective qualification, without identifying the original G4 stall. Current159c G1 and selected no-account G3 pass;135G4 windows are candidate prefix evidence, not a full pass. See [the scoped selection](docs/LOCAL_STREAM_MARGIN_AND_G4_CONTINUATION_20261029.md).
