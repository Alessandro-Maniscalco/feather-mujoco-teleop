# Teleoperation lessons

**Goal:** Apply the lessons of the Feather MuJoCo rebuild and SO101 commissioning to future changes.

## Product and control

- Start with a real operator task and the smallest useful control path. We made requirements and qualification machinery too elaborate before proving ordinary motion. Keep freshness, joint limits, local authority and modeled collision checks explicit; do not imply a certified collision-free path or guaranteed stopping distance.
- Test both arms with mirrored, realistic inward and outward movements. We initially missed a right-arm elbow-mirroring problem that the operator found. Test actual configuration and continuity, not just end-point reach.
- Test the actual Quest interaction: acquire at the controller grip position, not the laser; make recenter continuous during a grab; compare head/camera behavior with what the wearer sees. Component tests do not substitute for G2 wearer testing.
- Record observable fault and recovery causes automatically. The operator repeatedly had to report link faults, collision recovery and re-enable problems. Test the complete Stop, reset, Enable, grab and recovery sequence, not just individual buttons.
- Test a second browser document, not only initial page load and service cleanup. The staged preview displayed frames once but did not consume the rejoin notice, leaving the replacement document blocked. A fix must fence the old session and start disarmed; clearing the lease alone is insufficient.
- Separate a refused candidate target from a measured collision: a later valid target should allow the affected arm to continue without a new grab where the control contract permits. A measured hazard, stale coverage or a checker failure retains its own Hold/recovery rules. Sampled checks can miss contact between samples.
- Preserve original acquisition times, identities, order and independent local Stop. Receipt, retry or recording time must not refresh motion authority.

## Testing and evidence

- Exercise the actual callback, client and display contract with both controllers visible during collision Hold. An unrecognized hint aborted XR acquisition/rendering and hid short Stop presses; UI status errors must remain isolated from input, frame drawing and robot authority. Offline callback proof is distinct from optical wearer confirmation.
- Join each transport boundary separately: owner acceptance, native ACK receive, gateway queue/write and browser raw ACK. A successful socket write does not prove browser receipt. Event-loop timers are nominal budgets; late receipts never renew original input. Preserve unknown delivery instead of weakening the reader.
- Preflight the exact sealed reader/source pairing and strict regular-file constraints before long actuals. Hashes through a symlink and successful imports did not exercise the launcher guard. Test command-line restoration as well as its function: the actual restore exposed a journal argument collision after correct byte restoration.

- Separate a usability revision from a repair. A16.4% slowdown result against15% can justify a prospective20% experimental WAN allowance under delegated authority, but never improved-motion claims or rewriting the old failure. Retain dip, eligibility and all unrelated gates; reassess retained originals instead of repeating unchanged motion.
- Validate rejected attempts as carefully as delivered actions: original source≤local refusal≤containing observation, exact source clock/authority, a shared grip/release edge stream and matching original request/ACK. A future-source mutation exposed a reader gap that passing real runs did not reveal. Keep byte accounting independent of an unrelated motion verdict.

- A test's readiness witness must fence observed loss even if transport refuses that sample. Pin the decoder actually imported by a helper, including when the selected candidate is in another directory. Reproduce failures first, then replay retained originals before scheduling another expensive actual.

- Reproduce and isolate a failure before changing limits or rerunning a long campaign. V24 lost journal observations because the observer queue filled; this did not prove transport loss. Preserve the failed evidence and distinguish observer failures from robot behavior.
- V25 missed the resource-count gate: sleeping one second *after* a roughly 40 ms collection drifted to 7,064 samples rather than 7,200. A zero-cost mock missed this. Test timing code with realistic nonzero collection cost before an endurance run; use absolute schedules without inventing missed observations.
- V26 passed the declared MuJoCo G4, not the entire product. Its maximum resource-sample gap was 1.9842 s against a 2 s gate; that 15.8 ms margin is a measured result, not a scheduling guarantee. Thirty cold starts were historical with reviewed deltas, not thirty fresh starts. Older rolling raw was evicted after online validation and cannot be re-read under new rules. See [G4 result](DECISIONS_INDEX.md#decision-f737f3c16475).
- Do not invent a root cause. The V23 render pause was measured, but the available trace did not establish why it happened. Keep unknown causes and qualification scope visible.
- Validate test stimuli against the same target gates as operator motion. An arm-recovery test sent an initial 0.317 m jump through a 0.20 m gate and mistook correct rejection for a worker failure. Use realistic advancing targets and assert admission before diagnosing missing IK work.
- Measure Stop from original native receipt. Owner-dispatch time is a later boundary and hid an injected setup stall. Keep recognition latency separate from the prohibition on pursuit after recognition; missing original receipt is incomplete evidence.
- A latest-frame stream may legitimately skip a diagnostic frame. Offer bounded chart candidates, join the actually captured and presented identities, retain skips, and keep quality thresholds unchanged.
- Give shared test helpers unique import names. Two `test_runtime` modules selected the wrong `rig` in the combined run even though isolated checks passed. Verify mixed collection and spawned peers; repair the affected group without repeating unrelated tests.
- Resolve prerequisites through the exact owned-service environment. Hashing an existing LiveKit binary did not catch its missing service `PATH`; preserve that disabled startup failure and verify lookup before retrying.
- Run supported checks from a clean source checkout. A private fixture present on the developer machine can mask a broken export. Missing historical originals must skip explicitly; malformed supplied originals must still fail.
- Retain bounded failure context and concise durable summaries; avoid recording every successful test indefinitely. Preserve unique failures, provenance, current evidence and restore indexes. Only remove local originals after a verified private archive and dependency review.

- Check owner health for the current session and grab generations after release, before starting the park gesture. Browser Ready and empty grants alone did not establish post-release health; the first park request was correctly refused.
- When relocating a browser script, bind and test its full import chain. Copying the readiness helper alone left its relative control-wire decoder unresolved. Recheck both source and generated helper bytes before and after a run.
- Preserve 64-bit wire times as integers. JavaScript Number parsing can lose original timestamp precision; test boundaries beyond 2^53 using the shared typed decoder.
- Separate refused pre-transport attempts from accepted actions and ACKs. Account the exact original sequence, identity and disposition; do not infer receipt, rebase time or grant authority. A retry of the same B action is not a new action.
- After a broad external review, send only exact changed code and the enclosing guards needed for the next question. Include the actual call/branch: saying a loop “skips intervening_edge” was misread as omitting a guard, while the code rejects a candidate when that guard is true. Repeated full-context maximum-effort requests consumed time and quota without a verdict. A silent or interrupted review is not approval. Distinguish historical source pins from later qualification-only files before comparing hashes.

## SO101 and physical readiness

- A real encoder-based forward-kinematics pose is not an image calibration. The SO101 held-out registration error was approximately 119–162 pixels; an uncalibrated camera pose, intrinsics or image crop prevents a valid overlay. Do not deploy a single-pose visual fit as calibration.
- Capture the exact offending joint value, raw encoder tick, model limits, timestamps and authority state on a limit fault. The real wrist-flex fault lacked its offending read, so its cause is unresolved; separate offline reproductions are not proof of that cause. Quantization at limit boundaries needs explicit checking.
- SO101's five-degree-of-freedom arms cannot generally meet arbitrary six-degree-of-freedom wrist goals. Evaluate position, orientation, continuity and the tradeoff together; an orientation improvement can increase transient position lag.
- Simulation and attended hardware have different models, limits, camera/geometry calibration and stop behavior. Share operator semantics where practical, but never replace physical authority and safety checks by a simulation pass. The other chat owns physical setup. See [SO101 session handoff](DECISIONS_INDEX.md#decision-d69613914d1c) and [blocker review](DECISIONS_INDEX.md#decision-e326ba749569).

## Post-G2 endurance

- Continue verified unchanged-source coverage after an infrastructure failure when the selected scope permits it. We unnecessarily restarted two hours after storage exhaustion; the user redirected us to finish only 63 remaining windows. Preserve the failed run, verify original joins and state precisely what a restart cannot prove.
- Persist the statistics needed by an acceptance gate. Evicted per-cycle work values made the combined p99 unrecoverable; local percentiles cannot be averaged. A future recorder can retain bounded mergeable timing evidence, but this release makes no combined percentile claim.
- Preflight the actual private snapshot’s complete owner manifest, including transitive documents. Preparation and an owner-start receipt did not establish readiness; the omitted requirements file caused a zero-motion setup failure.
- Use the pinned interpreter and fail-fast orchestration. Distinguish local pending retirement from original ACK delivery, setup errors from plant faults, and microbenchmark savings from whole-cycle improvements. Preserve failures instead of rerunning until green.

## Collision-Hold follow-up

- Exercise the actual producer, display and XR callback together. A valid recovery hint missing from a display allowlist could abort both input and drawing before a unit-isolated display test noticed it. Presentation failures must not block original Stop acquisition; failed presentation evidence must remain invalid.
- Separate native acceptance, operator receipt and raw browser ACK proof. Socket-write success does not establish delivery; a later receipt never renews original motion input. Size qualification collection separately from transport patience, and preserve unknown delivery.
- Validate the full manifest builder and relative imports in the actual isolated layout. A sealed canonical candidate did not supply the overlay-relative camera path; preserve that zero-motion setup failure and test the exact reference before retrying. Compare relocation-sensitive identities from their original fields rather than ignoring changed hashes.
- Give maximum-effort external review enough bounded time to finish, and resume useful context instead of repeatedly creating hash-only sessions. Record tool access, findings and terminal results separately. A timeout or written interim finding is not completed approval.
