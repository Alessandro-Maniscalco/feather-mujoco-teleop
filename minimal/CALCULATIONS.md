# Active control calculations

**Goal:** Retain only work needed for the selected Rhoda teleop behavior.

| Calculation / location | Supplied behavior |
| --- | --- |
| Shared authenticated ingress/supervisor | Session/grab identity, finite input, original200/250/500ms freshness and irreversible Stop/release fences. |
| `target_rejection.py` | Current-wrist0.20m/1.5rad and original-source2m/s target rejection. Rejected input cannot renew authority or poison accepted history. |
| Two IK-only workers | Newest valid Cartesian goal to joint target; bounded work, original authority/deadline, no actuation. Existing redundant-posture bias fades within0.03rad of reserves; no added optimizer/generator. |
| `native_execution.py`, `native_driver/` | Export one Ruckig programme per axis, execute20×2ms MuJoCo intervals, enforce original per-interval authority and joint constraints, preserve measured qpos/qvel/effort/transforms and local deceleration. No second executing smoother. |
| `collision_monitor.py`, `collision.py` | One latest measured-state checker, unchanged modeled/interarm thresholds, no backlog, sticky negatives and original120ms clear coverage. Startup/Enable/park point checks remain. |
| Head/stick mapping and kinematics | Gravity pitch, direct robot-relative base/turn and torso, neutral arming and measured steering. |
| Lifecycle | Fresh Enable, continuous recenter/release, finite20s park and measured rest before reset/motor-off. |
| Capture/media/originals | Bind RGB, camera/wrist transforms and presentation by original identity/time; bounded diagnostics never grant authority. |

Removed from the active path: analytic stopping reserves, whole-motion/region
certification, next-reference collision validation, wheel-reaction scratch solving
and repeated high-rate Python programme/geometry work. The preserved reference
branch and old failed evidence remain. Acceleration/jerk/brake shaping does not
establish stopping time, distance or collision-free braking.

The native integration matched20 interval references/actual states and immutable
records in focused tests. Historical native full-course G1 comparison: complete supported work
p99/max36.73/44.14ms and start spacing44.15ms. The earlier Python full-route-v2
measured94.60/106.18/117.89ms on the same normal course. This is a whole-stack
comparison, not a controlled attribution to one optimization. The active supported
Python execution duplicate (~70lines) and its preview-only expiry injection were
removed after native replacement coverage; preserved branch/tests remain.
See [status](../docs/DECISIONS_INDEX.md#decision-6c33a3943990), [selected requirements](../REQUIREMENTS_and_SPECS.md)
and [collision decision](../docs/DECISIONS_INDEX.md#decision-a5388ebf7d84).
