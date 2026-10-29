# Opus review follow-up

**Goal:** Record selected changes and verification without expanding the teleoperation architecture.

## Selected prospectively

- R19: Authenticated permission-removing Stop or B press may latch without a usable clock proof or after input expiry only for the current connected owner/session and matching configuration/model/scene and Stop generation. It cannot renew a lease, start reset or restore motion; old Stop generations stay fenced. A delayed authenticated Stop may interrupt later motion in the same Stop generation; reset/session changes fence old requests. Ordinary motion freshness and all numeric limits remain unchanged.
- S06: retain the 40ms IK compute deadline, measured at worker completion; a published result consumed while its identity remains pending is judged at worker completion, not at poll time. An empty post-deadline poll may retire that pending association; no result cache or backlog is added. Current source/authority and endpoint validation still apply.
- S05/R02: a fresh deliberate Y may request ordinary Enable after any collision, checker or coverage Hold when current measured geometry is clear and fresh monitor admission succeeds. Persistent overlap still selects explicit held-Y/grab recovery. Clear geometry alone grants nothing. After a checker exception, fresh Y can re-enable only after a newer accepted clear monitor result; releasing held-Y recovery alone cannot clear that checker fault.
- R28 reset diagnostics: fresh, causally later authenticated stopped-state evidence with a newer Stop generation may reconcile diagnostic waiting only. It neither establishes delivery of an older packet nor clears Stop, authorizes reset or grants motion.
- R20/R24 body handoff: a non-authorizing body update inside a complete owned batch cannot erase prior neutral arming solely because timely, overlapping original TRUE health is processed later in that batch. Continuity uses current authority/edges, original source/proof expiry and bounded admitted-witness/owned-receipt evidence; a real, missing or ambiguous expired-health gap fences the affected channel. Still-fresh raw health retains its ordinary behavior. No old motion source is renewed, actions are not reordered, and no queue/history is added.
- R20/R24 follow-up: accepted S12 stamp-mismatch health handoffs preserve the grab but withdraw affected body arming when original/native continuity is unproved; this does not create a health-loss mode transition. Record bounded original continuity predicates and affected channels in existing action evidence.
- R21 diagnostics: record failed native programme export/install in the existing bounded event history; no new queue or control authority.
- Prospective WANv2:500ms ordinary original input/state/B/reset/health continuity; preserve v1400ms and local200ms as separate names. The first current-source v1 replay had1.533/1.557ms conservative health gaps. V2 adds100ms silence-expiry allowance, without changing numeric limits, feedback, receivedStop, collision coverage, video or200ms held-Y recovery. It is not admitted before a fresh actual.
- Transport restriction: expired same-edge health continuation without an owned native receipt is fail-closed. The selected cloudpush profile supplies that receipt; historical SDK-delivery profiles do not. Fresh raw health remains ordinary admission; S12 old-stamp grabs may survive while body arming is withdrawn. No SDK receipt is inferred.
- Keep the existing200ms held-Y policy; WAN collision-escape usability is still unqualified. Do not silently widen it.
- WAN-v2 continuity only: prospectively permit20% eligible low-speed time after the return-heavy original failed at16.37/16.34%. Keep250ms maximum dips,2s minimum eligibility, local3%, WAN-v115% and all other checks. This accepts brief slowing, not improved motion; preserve the original15%Fail and separate new-rules reassessment. [Evidence and tradeoff](WAN_CURRENT_COVERAGE_20261029.md).

- S12 stream backpressure: permit only exactly accounted pre-transport refusal of replaceable state updates and redundant physical-edge heartbeats. New edges and accepted action/ACK traffic remain strict. [Criteria](#s12-stream-backpressure).

Qualification and final source bindings will be recorded separately. No new smoother, extrapolation, stopping envelope, physical capability or endurance claim is selected.

## S12 stream backpressure

A refused heartbeat must match an earlier original request for the same physical edge and current authority, with an eventual exact qualified owner ACK. A refused identical B retry retains its original action bytes, source and stamp; every accepted copy and ACK must match, and original first-native-receipt Stop timing remains binding. Owner application or Stop before refusal is not inferred.

This weakens delivery of each constructed refresh. A final update may also be refused, leaving the last admitted reference subject to its original expiry, a later accepted update or Stop. Unknown delivery, new-edge loss, source mutation and unexplained gaps fail. The held-Y recovery limit remains 200 ms; the current S12 qualification excludes Y-true recovery heartbeats.

The original strict Incomplete reports remain, alongside versioned original-data readers and negative controls. Selected simulation results and their scope are described in [RELEASE.md](../RELEASE.md); private raw evidence is not bundled with the source.

## Qualification follow-up

`1dc2c6f` repairs two confirmed evidence-workflow defects: original focus/tracking loss now fences the park-readiness witness, and the manifest includes the actual in-place helper decoder even with an alternate candidate directory. Refused loss reports and delayed pre-loss ACKs are covered. `b90ec19` also rejects malformed sample times and conservatively withdraws readiness for missing/non-TRUE sampled health. Two closed browser-record replays preserve the prior witness timing; the controller and original actuals are unchanged. Conditional owner/profile review questions were resolved against their enclosing guards and shared profile construction without adding code.

The final short Opus review confirms that the helper cannot preserve readiness through malformed or unknown sampled health or grant authority. Root verified the remaining producer assumptions: the bound browser emits a bounded sample array and original monotonic times, writes each original row before checking readiness, and aborts qualification on malformed evidence. Unobserved upstream loss and arbitrary external record consumers are outside this result. No confirmed finding remains in this selected review scope.
