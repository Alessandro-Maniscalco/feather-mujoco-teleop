# Minimal MuJoCo teleoperation

**Goal:** Usable real-scale Quest teleoperation under the user-selected Rhoda safety scope.

[Current requirements](../REQUIREMENTS_and_SPECS.md), [tests](../TESTS.md) and
[status](../docs/DECISIONS_INDEX.md#decision-6c33a3943990) distinguish intended behavior from measured passes.
The active runtime retains original target rejection,
joint position/velocity/torque constraints, modeled collisions and local
Hold/SoftStop. Analytic stopping reserves and derivative/tracking
certification are removed from this active path. [Decision](../docs/DECISIONS_INDEX.md#decision-c6d883c0161e).

The owner controls actual MuJoCo actuators, with two IK-only arm workers, one local native executor and one latest-state
collision worker. One generator executes per axis. It starts Disabled. Y enables/parks, X recenters
without disturbing a grab, B latches Stop, and direct wrist-proximity grips
acquire the arms. Left stick drives/turns; right-stick vertical lifts, without
L3/R3 and after each stick's current-authority neutral observation.
[Controls](../docs/DECISIONS_INDEX.md#decision-b4e13c82f9c7).

`check.py --test-file TEST_FILE` runs focused checks. `run.py` is a synthetic-input
MuJoCo demo without pixels. `preview.py` starts finite native RGB/browser viewing;
`--attended` supports10–1800seconds with an owned parent. Optional bounded
recording preserves originals; missing evidence never grants motion authority.
Original input/feedback/presented-capture limits remain200/250/500ms.

The collision worker checks the newest coherent measured configuration, including
inter-arm geometry with declared thresholds/exclusions. It skips intermediate
states without a queue; pursuit requires clear original120ms coverage. Hazard,
checker failure or expired coverage Holds locally. These sampled checks do not
establish collision-free whole motion or braking.
Local Hold/SoftStop requests deceleration/support without a guaranteed stopping
time or distance. No physical SDK/CAN/motor/camera owner, depth map, hardware
emergency stop or unqualified hand is implemented by this simulation.
