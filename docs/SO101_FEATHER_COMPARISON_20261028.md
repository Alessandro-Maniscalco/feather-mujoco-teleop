# SO101 and Feather control comparison

**Goal:** Preserve common operator behavior while distinguishing the MuJoCo and physical-arm implementations.

The comparison uses the SO101 pt2 session handoff and the actual attended profile in `so101/commissioning-20261027/quest-preview-fork-20261027/hardware-readiness/orientation-integration/profile/`, alongside `minimal/runtime.py` and `neck-follow/candidate/src/teleop_v2/ik_targets.py` for Feather. The SO101 hardware session ended with an unresolved wrist-flex limit fault; its current physical operation is not established by this comparison.

| Behavior | Feather MuJoCo | SO101 attended profile |
| --- | --- | --- |
| Candidate cannot be accepted | A modeled endpoint collision, IK refusal or invalid target brakes the affected arm; fresh later targets can be submitted without automatically revoking its grab. The peer arm remains independently controlled. | A sampled candidate that introduces or worsens modeled penetration is blocked for that side at measured position; the peer candidate can still be checked and admitted. Later goals can be tried. |
| Measured hazard | Fresh measured collision, failed or stale sampled coverage enters supported Hold; held-Y with fresh grab is the explicitly acknowledged simulation recovery. | The sampled candidate gate compares with measured contacts, but the attended lifecycle also has separate disable/enable checks. Existing contact may prevent re-enable; no general collision bypass for real hardware is implied. |
| Geometry and kinematics | Simulated full body and two seven-joint arms; head, wheels and torso are controlled. | Two physical five-joint SO101 arms plus grippers; separately calibrated motor encoders and fixed iPhone camera. |
| Safety evidence | Sampled modeled contacts, joint limits and local Hold; no guaranteed collision-free motion or braking envelope. | Sampled modeled contacts and separate attended hardware authority/encoder checks; no physical force, stopping-distance or complete-path guarantee is established. |

These are intentionally similar operator semantics, not interchangeable implementations or proof of physical equivalence. An IK refusal is not necessarily caused by collision. New Feather tests exercise the real IK endpoint checker and owner with synthetic arm/base and inter-arm collision candidates, followed by a valid goal under the same grab. The inter-arm owner test substitutes a saved synthetic observation; it does not execute a trajectory into that posture. A measured collision and an unreachable desired target remain distinguishable in diagnostics. Original timestamps, Stop and target limits remain binding on both paths.

On 2026-10-28, three existing SO101 tests passed with fake buses and a MuJoCo model: sampled worsening-contact rejection with an improving escape and the other arm admitted; continued grab after a refused IK result; and later valid writes after an injected collision block. They are offline checks and do not resolve the prior real wrist fault or qualify live hardware.
