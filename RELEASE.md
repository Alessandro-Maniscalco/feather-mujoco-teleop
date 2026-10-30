# Private simulation source handoff

**Goal:** Identify the verified implementation and the scope of this private source-only release.

The initial tested implementation is commit `027ad38a1db73db8c2cf2c1bd80f45051363c2cd`; published handoff `9438715` adds documentation. Subsequent post-G2 cleanup removes unused retirement bookkeeping, repairs qualification tools and avoids duplicate copies while materializing native output. All 20 original intervals, checks and records remain. Product controls, UI, IK, profiles and numerical limits remain unchanged. The post-G2 tested implementation is `5d8dedc323032180130bc95c07ee1a8b090c738b`; later release edits only document results. G4 completed the user-directed [segmented storage recovery](docs/G4_SEGMENTED_RESUME_DECISION_20261028.md); old failed verdicts retain their original rules. Robot assets, environments, native binaries, recorded sessions and private historical fixtures are external. See [setup](README.md), [source map](STRUCTURE.md) and [tests](TESTS.md).

## Verification

An independent local checkout installed locked dependencies, verified 32 external assets and built its own native components. The one development selection produced 1,187 Python passes, 75 historical skips and four test-helper import failures. After the test-only fix, the affected combined selection passed 123 tests with one historical skip. The Node selection passed 157 with one optional historical skip. Unaffected results were reused by checked dependencies; the original failing run remains preserved. This is not a claim that every historical test is portable or passing.

A fresh 32-second simultaneous arm, head, base and torso MuJoCo course passed all 100 selected checks. Its local observations were:

| Measurement | Observed | Selected limit |
| --- | --- | --- |
| Owner work p99 / maximum | 39.579 / 54.391 ms | 50 / 100 ms |
| Maximum owner start spacing | 54.893 ms | 100 ms |
| Original Stop receipt to dispatch-batch completion | ≤14.837 ms | 65 ms recognition |
| Moving software display | 23.43 distinct submissions/s | ≥22.5/s |
| Left / right wrist excursion | 1.037 / 1.041 m | ≥0.25 m and ≥80% requested span |
| Left / right peak wrist speed | 0.495 / 0.496 m/s | ≥0.15 m/s |

All 15,098 offered action records matched original acknowledgements, including explicit rejected decisions; zero remained unconfirmed. The owner retained 92,796 originals and owned processes exited cleanly. Focused rejection, joint, modeled/inter-arm collision, Hold, recovery and transaction checks support the course. Prior current-model mirrored crossing and camera replays use explicit changed-path applicability; they are not fresh final-source crossings. Detailed originals and failure evidence stay in the private qualification workspace.

## Operational boundary

This is a Linux MuJoCo developer handoff. Software Stop depends on owner scheduling; sampled collision detection does not guarantee collision-free motion or stopping distance. The operator accepted the full Quest G2 test on 2026-10-28 at implementation `9438715`; that wearer test is complete and will not be requested again. Subsequent cleanup preserves controls, UI and limits, with native-output equivalence checked separately. A fresh local modeled 120 ms course on `5d8dedc` passed 100/100 checks, with 15,519 original offer/ACK joins and an original Stop-to-batch-finish upper bound of 17.281 ms. A strict supplement proves one refused redundant Stop retry; the generic incomplete receipt and earlier park-expiry failure remain preserved. This is not actual WAN qualification.

G4 passes the selected segmented scope: 177 retained plus 63 fresh 30-second windows, 7,200 moving seconds, 100 planned acquisitions per arm and 50 tracking recoveries. The additional restart pair is separate. Fresh suffix work p99/max was 43.503/63.329 ms, maximum start spacing 64.786 ms; all 44 suffix checks passed and teardown was clean. Cold starts reuse 30/30 passing cases by reviewed disabled-path dependencies. There is no combined two-hour p99 or uninterrupted state, memory or leak endurance claim. The historical V26 pass remains separate. Physical commissioning is outside this shipment.

Recipients need authorized access to the pinned model assets for asset-dependent use; hashes do not provide the assets. No asset redistribution rights or project-wide public-source license are granted. [Dependency notices](THIRD_PARTY_NOTICES.md) describe the source-only boundary. The source-only handoff is published in the private `Alessandro-Maniscalco/feather-mujoco-teleop` GitHub repository; assets and recordings remain external.
