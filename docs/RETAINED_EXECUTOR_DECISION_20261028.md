# Retained executor, rollback, and Stop receipt

**Goal:** Use a sole-owner retained native executor and correct the G1 receipt boundary without changing freshness or timing limits.

Construct and verify one native context while disabled before control ingress, retain it through motor-off, and let only the owner execute physics. Fresh Enable and post-reset held-Y recovery rearm from measured rest under the original authority and freshness gates. Native Stop can clear only after the separately acknowledged reset for the current Stop generation; numerical faults cannot clear through rearm. Same-generation moving collision recovery retains the current executor and reference.

Before a destructive rearm, retain a preallocated checkpoint of native axis/Hold state and a preallocated control buffer. On a failed or expired transaction, restore the prior native and supported plant/reference state only when its identity and native fences still match. A newer Stop, native fence or numerical fault is never erased; if native restoration is unavailable, revoke authority and report a fault. Commit discards the checkpoint. This fixes the reproduced rejected re-Enable with a 1 mrad supported tracking residual.

A second preallocated native context would avoid copying the axis checkpoint, but doubles the larger driver and MuJoCo mass scratch, and adds context swaps, two owned destructors and standby lifetime. The checkpoint is smaller and keeps one physics executor. It does not introduce a control worker, queue, cross-thread MuJoCo access or certified stopping guarantee.

Use the accepted stopping B's original `native_received_ns` for the 65 ms recognition interval and bind the first recorded latched flag to that ACK's session and Stop generation. Report missing or invalid original receipt as unavailable; do not substitute owner dispatch. Preserve owner-dispatch timing for existing no-pursuit/support observations. Earlier qualification verdicts and timestamps remain unchanged.

Verify and bind native artifacts at owner startup; the retained library is not reloaded or rechecked at every Enable. Qualification recording rejects on-disk bytes changed since that startup binding. This trades per-admission disk-drift detection for avoiding filesystem waits on the sole owner. The native rearm and checkpoint have fixed loops and no native allocator, filesystem or peer calls. Python and OS scheduling are not hard-real-time guarantees.

This prospective implementation requires qualification of the integrated artifact. The existing priority ingress checkpoint is exercised before the next native physics call; no cross-queue ordering before the Enable ACK or universal response-time bound is claimed. A deliberately stalled owner fails the corrected original-receipt reader.
