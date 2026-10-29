# Opus review follow-up

**Goal:** Record selected changes and verification without expanding the teleoperation architecture.

## Selected prospectively

- R19: Authenticated permission-removing Stop or B press may latch without a usable clock proof or after input expiry only for the current connected owner/session and matching configuration/model/scene and Stop generation. It cannot renew a lease, start reset or restore motion; old Stop generations stay fenced. A delayed authenticated Stop may interrupt later motion in the same Stop generation; reset/session changes fence old requests. Ordinary motion freshness and all numeric limits remain unchanged.
- S06: retain the 40ms IK compute deadline, measured at worker completion; polling phase cannot invalidate an otherwise current completed result. Current source/authority and endpoint validation still apply.
- S05/R02: a fresh deliberate Y may request ordinary Enable after a collision-coverage Hold when current measured geometry is clear. Persistent overlap still selects explicit held-Y/grab recovery. Clear geometry alone grants nothing.
- R28 reset diagnostics: fresh, causally later authenticated stopped-state evidence with a newer Stop generation may reconcile diagnostic waiting only. It neither establishes delivery of an older packet nor clears Stop, authorizes reset or grants motion.
- R21 diagnostics: record failed native programme export/install in the existing bounded event history; no new queue or control authority.
- Keep the existing200ms held-Y policy; WAN collision-escape usability is still unqualified. Do not silently widen it.

Qualification and final source bindings will be recorded separately. No new smoother, extrapolation, stopping envelope, physical capability or endurance claim is selected.
