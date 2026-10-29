# Private MuJoCo source candidate

**Goal:** state the tested behavior, source-only handoff and practical limits.

The operating source is `c6c15a4`: the collision-Hold XR repair, recovery fences and selected local ordinary receipt margin. Final qualification/test and documentation changes preserve those operating bytes. Robot assets, native binaries, environments, recordings and private historical fixtures remain external. Follow [setup](README.md), [how it works](docs/HOW_IT_WORKS.md), [structure](STRUCTURE.md) and [development checks](TESTS.md).

| Evidence | Result and attribution |
| --- | --- |
| G1 | Fresh c6 realistic 32 s whole-body course passes 101 checks, composed with unchanged159 target/joint/collision/Hold/SoftStop/XR components. 15,635 action/ACK copies match; no unknown action in that short course. |
| G2 | User accepted `9438715`; never requested again. The later specific optical Hold-vibration check remains pending and is separate from G2. |
| G3 | Selected no-account 159 full768sample/50:50 and204ms assumed80:20,20:80 replays plus declared expiry/cut/fresh-session probes. c6 effective WAN behavior is unchanged; this is reuse, not freshc6 WAN actuals. 27 cut ACK deliveries remain unknown. |
| G4 | Thirty 159 cold starts reused by explicit dependency assessment plus fresh c6 startup; 135 validated159 windows and 105 freshc6 windows total 7200 moving seconds, 100 planned acquisitions/arm and 50 tracking recoveries. Fresh-session startup grants are reported separately. |

| Measurement | Observed value |
| --- | --- |
| Fresh local wrist excursion, left/right |1.037 /1.041m |
| Fresh local supported owner work p99/max |24.699 /33.939ms |
| Fresh local maximum owner start spacing |43.787ms |
| Fresh local native Stop receipt→batch-finish upper bound |1.078ms against65ms; source-semantic inference, not physical stopping time |
| G4 suffix supported work p99/max; start maximum |44.983 /63.970ms;65.412ms |
| G4 suffix sampled resource peaks |5,497,815,040B summed RSS;25 processes;233 threads, within6GiB/64/512 |
| Public TCP RTT baseline mean/p50/p95/p99 |185.992 /184 /200 /201ms; mean adjacent within-batch jitter6.499ms |
|159 WAN input→completed software-draw fits |496–509ms across selected courses; descriptive, not optical/per-event bounds |

The local ordinary transport now waits nominally1000ms; original local input still expires at200ms. Feedback250ms, video500ms, held-Y200ms, Enable-ACK500ms, priority/clock150ms, native Stop65ms and sampled collision coverage120ms remain. Explicit WANv2 ordinary input remains500ms; it permits longer pursuit after silence and does not qualify WAN held-Y recovery. Event-loop timers are not hard real-time guarantees.

The confirmed collision-Hold defect was two valid recovery hints missing from the display allowlist: tracked controllers could throw before XR input and drawing. The repair admits the hints and contains presentation errors while preserving independent input/Stop acquisition and invalidating failed presentation evidence. Actual-callback regression changes from8fail/3pass to11pass. This does not by itself prove the reported optical shaking is gone. [Repair](docs/COLLISION_HOLD_VIEW_FIX_20261029.md).

Qualification receipt collection now has a finite 3000 ms event-loop budget after inputs stop. It emits no new motion input or lease, records original ACK disposition and fails incomplete on missing required receipts. Affected final private integration checks passed 107 Node cases (two optional historical-fixture skips) and 18 Python cases plus 2 subtests. The exported-source verification is recorded separately; no new full-suite pass is implied by those counts.

G4 uses the explicitly selected [evidence composition](docs/QUALIFICATION_EVIDENCE_SCOPE_20261029.md). It individually joins grab/tracking/release events, while other action types have declared counters and state observations; it does not prove a per-action receipt for every endurance command. Full-action short-course evidence is separate. There is no exact combined two-hour p99, uninterrupted endurance or uninterrupted leak claim. The suffix terminal Stop is latched, but its reader does not report a separate native Stop latency. Older evicted raw bytes cannot be replayed with a broader reader.

Opus 5.5 max had actual sandboxed repository Read/Bash/edit/test access. Review 4 completed on 159 with no blocking defect in its reviewed changes. Review 5 found the stale timeout assertion and short terminal drain; both are addressed by tested qualification-only patches. Bounded later requests without a terminal result remain Incomplete, not approval. The private archive retains all original failures, readers, manifests, review transcripts and detailed admissions under `opus-full-access-20261029`. Earlier release descriptions remain in Git history.

This is MuJoCo software, not physical commissioning. Sampled modeled collisions may be missed between observations; there is no collision-free trajectory or guaranteed braking-distance claim. Actual geographic video-loaded/IP-loss, optical latency, WAN held-Y escape and physical Feather operation remain outside the result. SO101 commissioning belongs to its separate owner. [Notices](THIRD_PARTY_NOTICES.md) retain the external-asset and source-only boundary.
