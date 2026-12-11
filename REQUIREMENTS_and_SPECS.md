# Teleoperation requirements and specs

**Goal:** Goal, intended behaviour, acceptance criteria, exclusions, and unresolved decisions.

Build usable Quest-controller teleoperation with SDK-compatible command semantics,
robot-local motion authority, and an eventual cloud link. Current scope is MuJoCo
actuation with synchronized RGB and measured capture metadata.

This is the current consolidated specification. R01–R28 keep their identities.
Requirements describe outcomes; specs define the selected controls, limits and
implementation constraints. Both are binding. Selection does not establish a
qualification pass; see the [staging status](README.md) and the
[historical status index](docs/DECISIONS_INDEX.md#decision-6c33a3943990).
Protective behavior, operator controls and usability criteria are distinct.
S09–S11 failures report degraded usability; they do not themselves latch plant faults.
These are project criteria, not safety certification.
The current motion-safety scope is the user-selected Rhoda baseline: reject bad
targets, constrain joint position/velocity/torque, detect modeled collisions and
provide local Hold/SoftStop. This file supersedes conflicting historical safety
guarantees. Profile acceleration/jerk and brake settings may shape motion; they
do not impose certified stopping or tracking guarantees. [Decision](docs/DECISIONS_INDEX.md#decision-c6d883c0161e).
Read [CONTEXT.md](docs/DECISIONS_INDEX.md#decision-86fee53c3330) for the system map and [TESTS.md](TESTS.md) for
coverage, commands and duration estimates.

## Requirements: intended behavior

| ID | Required outcome |
| --- | --- |
| R01 | One lifecycle distinguishes disabled, supported Hold/Stop, parking, parked and motor-off; blockers have explicit reasons and scope. |
| R02 | Start disabled, arms and camera down. Fresh deliberate Enable needs authoritative ACK and health gates; restart/reconnect never restores motion. Failed executor setup must not acknowledge Enable or leave partial operator authority; retain previously supported Hold and report actual support and cleanup outcomes. |
| R03 | One authenticated session controls the plant. Preview is read-only; old identities and epochs cannot regain authority. |
| R04 | Reject stale references using original per-channel intent times. End ordinary pursuit on expiry; local Hold/SoftStop or acknowledged finite parking may follow. New traffic cannot renew an older executing reference. |
| R05 | Authorize every physics interval from coherent, advancing measured feedback; cached, future, regressing, torn or skewed observations cannot authorize motion. |
| R06 | Require a fresh authenticated presented frame and exact input/capture witness. Other traffic or newer pixels cannot renew old input. |
| R07 | Follow newest cumulative intent without backlog catch-up. Reject replay/reordering. A submitted result may start after newer input arrives, only within its own original S01 intent expiry and authority; newer traffic or result receipt cannot renew it. No separate newest-input lag bound is promised. |
| R08 | Handle Stop and stale-reference rejection locally without waiting for planner, network, media or logging replies. Bound resources, process lifetimes and cleanup. |
| R09 | Acquire, plan and recover each arm independently; shared dependencies or coupled collision hazards may hold both. |
| R10 | Acquire by placing the controller grip point at the measured tool-point sphere and freshly squeezing at green proximity. On the 4310 this point is centered between the distal jaw tips. Laser aiming cannot acquire. |
| R11 | Map controller motion predictably in named calibrated frames, with explicit units, gains and tool/control-point offsets. Useful inward and outward arm reaches use continuous bounded redundant-posture selection; reduce avoidable joint-position boundary stalls where a feasible posture exists, without weakening joint/torque limits or claiming every target reachable. Equivalent mirrored arm inputs use shared posture calculations; qualify shoulder/elbow/wrist reflection with declared CAD/TCP offsets and tolerances, not endpoint reach alone. [Decision](docs/DECISIONS_INDEX.md#decision-0ea7c2dc4ffd). |
| R12 | Enable, grab/release, recenter, gain and park transitions preserve continuity. Release brakes/Holds that arm; it does not home or disable. |
| R13 | Fresh head motion updates local viewing and smoothly follows with the neck. Pitch stays gravity-referenced; the image follows measured capture-camera/base transforms. |
| R14 | Deliver correct synchronized RGB eyes with consistent projection, calibration and frame identity. Declare source baseline, headset IPD and view/control scales; qualify detail with timing and freshness. |
| R15 | Register wrist spheres using matching capture identity and measured source-time geometry. Missing geometry/calibration cannot turn acquisition green. |
| R16 | Constrain joint position, velocity and torque to the selected simulation values. Detect collisions/proximity against modeled robot and environment geometry, including between the arms. Actuate through controls; no post-initialization qpos writes. No whole-motion collision validation is required. |
| R17 | Reject targets containing invalid numbers, excessive pose jumps or excessive Cartesian linear velocity. State each selected threshold and report the rejection reason. |
| R18 | Owner-visible rejected/stale references enter local supported Hold. Malformed pre-admission packets cannot grant or renew authority. Detected collisions and declared plant/driver faults request SoftStop and report their scope. An explicitly held-Y simulation recovery may suspend collision enforcement; other authority, numerical and freshness gates remain binding. Hold/SoftStop decelerate locally without guaranteed stopping time, distance or collision-free braking. Report checker exceptions and the actual policy. |
| R19 | B latches global software Stop with support retained. Reset is separately deliberate, gated and acknowledged; show its gesture and fresh identity-qualified owner blockers, or unavailable. [Diagnostic reconciliation](docs/OPUS_REVIEW_DECISIONS_20261029.md) may use newer causally later Stopped evidence without claiming receipt of an old request. It clears teleop Enable/calibration. Fresh Y is required to resume; Y cannot clear Stop/fault. Software Stop is not a hardware emergency stop. Authenticated permission-removing Stop or B press may latch without a usable clock proof or after input expiry only for the current connected owner/session and matching configuration/model/scene and Stop generation. It cannot renew a lease, start reset or restore motion; old Stop generations stay fenced under this exception. |
| R20 | Authority/tracking/session loss fences old grabs and targets. Recovery needs applicable fresh release, Enable/calibration and acquisition; no automatic rearm. |
| R21 | Preserve bounded nonblocking original diagnostics and fault/review history; exclude secrets and report missing evidence. The G1 and G4 runners record owned-cleanup evidence independently of other validation failures. Queue independent fault analysis without control, rearm, deployment or human-review authority. |
| R22 | Join original input, admission, reference, measured response, capture and presentation by identity and uncertain clocks. Software timing cannot establish optical delay. |
| R23 | Bind results to exact source/build, dependencies, configuration, model/calibration/tool and route. Demonstrate reproduction/cleanup and retain failures. |
| R24 | Drive from left-stick deflection and lift from right-stick vertical deflection without a stick-click modifier, under all authority gates. Neutral, authority/tracking loss or expiry brakes the corresponding motion locally; camera/wrist transforms remain coherent. |
| R25 | Enable hands only after capability qualification. Supported hands use proportional triggers; normal release opens, while Stop/fault never automatically drops an object. |
| R26 | Share one control mapping across acquisition, protocol, owner and tests. Repeated active-grab recenter preserves motion; gain changes remain explicit and released-only. |
| R27 | Verify declared axes, units, limits, inertia, payload, TCP, camera and collision geometry before control; reject missing/mismatched capabilities. SDK-parity claims identify inspected source and physical differences. |
| R28 | Show accurate scoped health/lifecycle status and keep unaffected viewing responsive. Distinguish tracking/focus Hold from plant faults; bound recovery and stale resources. During disarmed browser rejoin, report Hold only for an identified rejoin health fence without another health loss; preserve the fence until a fresh-time deadline and measured-rest check admits recovery. A fresh Stop during rejoin remains latched and cannot restore authority or by itself prevent a disarmed recovery. |


Staging implementation note for R08: [portable launch](docs/PORTABLE_LAUNCH_DECISION_20261028.md) retains the same process ownership and finite cleanup while avoiding a fixed host interpreter and asset path. It is prospective and does not transfer historical qualification.

R21/R23 source-release recording: new v2 manifests bind the included current contract, executing inputs and loaded model/configuration bytes. They explicitly exclude archived decision contents; historical v1 provenance remains unchanged. [Scope and tradeoff](docs/SOURCE_RELEASE_DECISION_20261028.md).

R02/R08/R19/R23 use a retained, startup-verified native executor with bounded rearm and rollback. Original native ingress receipt anchors the unchanged 65 ms Stop check; missing receipt is incomplete. Per-Enable disk verification is replaced by startup binding and recording-time drift rejection. [Decision and limitations](docs/RETAINED_EXECUTOR_DECISION_20261028.md).

R21 recent-history clarification: a bounded debug window continues retaining the newest valid original rows after optional full-stream recording fails. Preserve recorder refusal/exception, cumulative loss and the incomplete verdict; a current window cannot replace missing full originals. [Decision](docs/RECENT_DIAGNOSTIC_HISTORY_20261029.md).

R08/R19/R28 presentation isolation: optional status/hint drawing errors must not prevent original XR button/pose acquisition or priority B Stop emission. Retain bounded error evidence and retract that frame's presentation authority; collision Hold cannot rearm. [Confirmed hint defect and repair scope](docs/COLLISION_HOLD_VIEW_FIX_20261029.md).

R19/R20 recovery clarification: the required fresh Y release/press is scoped to current authority and input-health continuity; a heartbeat cannot revive a gesture from before loss/reset. Genuine fresh grip presses remain acquisition, without another Y gesture. [Owner and readback corrections](docs/OWNER_RECOVERY_AND_READER_FIXES_20261029.md).

## Specs: selected operator controls

| Input | Action |
| --- | --- |
| Fresh Y while disabled | Enable support after ACK; camera stays down until fresh head control. Initial X is unnecessary. |
| Hold Y while freshly grabbing an arm | Enter explicit acknowledged MuJoCo arm recovery, including from collision Hold. Permit direct wrist-proximity acquisition and arm tracking despite modeled collisions; do not require a separate long-Y Enable/park gesture or measured rest solely for collision recovery. Keep collision diagnostics and an explicit warning. |
| Release Y after recovery | Restore normal collision enforcement. If current geometry is freshly clear, retain enabled support and continuous calibration/control; otherwise enter supported Hold and revoke affected grabs. Never automatically resume a held channel. |
| Fresh Y hold while enabled, without a recovery grab | At 3 continuous seconds, latch one validated park; finish after release, then remain parked/disabled until fresh Enable. A Y press used for recovery cannot also park. |
| Head | Gravity-referenced pitch and smooth neck following; looking down never becomes the new forward direction. |
| X, including active grabs | Recenter alignment without changing the active grab basis, snapping the neck or revoking acquisition. |
| B | Latched global Stop. Release, then a fresh 2-second hold/release while stopped may request reset under health/rest, released-grip and neutral-stick gates. |
| Corresponding side grip | Fresh direct tool-point acquisition. Release brakes and holds that arm. See the 4310 stereo registration below for translation and rotation. |
| Index trigger | Proportional closure of a supported hand. The 4310 sim maps released to 95 mm open and fully pressed to zero nominal gap. |
| Left stick | Robot-relative forward/back and SDK-convention left/right turning; no L3 hold and no sideways assignment. Neutral brakes the base. |
| Right-stick vertical | Torso up/down without holding R3. A, stick clicks and right-stick horizontal have no assigned motion action. |

### Linear 4310 movement baseline

- Each controller drives its corresponding jaw-tip center. The target uses the inverse transform of the displayed stereo frame. Set the simulation baseline to twice the measured headset IPD. Outside the close-handoff correction, 10 cm of controller movement commands 20 cm in MuJoCo and appears as 10 cm in the headset. Wrist rotation follows relative to the grab at 1×. The left and right assignments persist when the hands cross. R10, R11, R14, R15, R26 and R27 apply.
- Blue dots show the controller control points during and after a grab. On Touch Plus the control point is the shell nose estimated from its grip pose. The dot continues to follow the controller after release. The arm brakes under R12 and moves again only after fresh acquisition.
- During a close side-by-side approach, the registered jaw targets can ease sideways toward each other by up to 47.5 mm per hand in headset space at 100 mm/s. The lateral axis comes from the headset heading when both grips acquire. The correction preserves the height and fore-aft stagger of the pair, tapers out with separation or stagger, and eases out for the remaining hand on release. It never reduces lateral separation below 52.5 mm in headset space. When two Touch Plus noses face each other, the mapping instead tracks their physical endpoint estimates directly. The baton practice scene allows intended distal contact while retaining measured reach, joint limits and other inter-arm collision checks.
- A full jaw command takes one second in the simulation. Head-follow pan and tilt references are capped at 0.5 rad/s. The jaw timing is a simulation setting pending a hardware measurement.
- The baton practice scene uses 480×300 per eye. It checks upcoming robot self-contact at the native reference boundary. Motion that would deepen or create unintended self-contact holds locally. Clear or separating motion can resume on fresh input with the same Enable and grip. Props and the stand still participate in MuJoCo contacts. Intentional fingertip contact, B Stop, input expiry and numerical limits retain their declared behavior.
- A reachable wrist point can settle through bounded intermediate targets when the measured wrist trails continuous input. When rigid-pose IK cannot solve a target, the 4310 preview can try its position with relaxed orientation, using the original deadline and the same collision checks. Track and verify settling, crossing, release continuity and the absence of sustained motion on reconnect. [4310 setup](docs/QUEST_4310_SETUP.md) · [Gripper model and controls](docs/FEATHER_LINEAR_4310.md)

Enable reserves the fresh calibration identity for the first released, ungrabbed
initial alignment; that alignment consumes the reservation without another identity
change. Later calibration/recenter keeps its existing revision and continuity rules.
Loss, Stop/reset, another authority operation or mapping change fences the reservation.
Only the exact positive initial-calibration receipt may reconcile its retained
request/mapping before500ms from the original source, without granting motion or
renewing any original input. The app retains that same pending request until this
fixed bound rather than retrying at200ms. [Decision](docs/DECISIONS_INDEX.md#decision-03232bed86d9).

Each stick first needs a centered observation in the current authority; subsequent
deflection drives its assigned motion without a click. Authority/tracking loss
fences this arming, so Enable, reset or reconnect with a deflected stick cannot
restart base or torso motion. Centering the corresponding stick brakes it.
Complete owned batches preserve prior neutral arming only across proved original-health continuity; genuine health gaps retain their loss fences. [Batch-handoff decision](docs/OPUS_REVIEW_DECISIONS_20261029.md). Ordinary command expiry brakes without erasing that neutral observation by itself;
a new fresh ordered sample may resume only while the same authority remains valid.
[Fresh-input transition decision](docs/DECISIONS_INDEX.md#decision-03232bed86d9).

Held-Y plus fresh-grab recovery is a manual MuJoCo escape mode, never autonomous
retreat or a safe-path guarantee. Modeled collision checks continue as diagnostics;
collision/coverage gates are suspended only during explicit recovery. Preserve
original200ms Y authority, including native interval fencing; loss revokes recovery
irreversibly for that gesture. Y cannot clear B Stop, numerical/plant faults or
stale input/feedback/video. Retain direct measured-wrist acquisition and ordinary
limits. [Current decision](docs/DECISIONS_INDEX.md#decision-1432e549e62b),
[superseded entry protocol](docs/DECISIONS_INDEX.md#decision-c7f06feb5ce0).

Qualify useful left-to-right and mirrored cross-body movement with the actual
command orientation, shoulder/elbow posture and measured dynamics. Compare
bounded IK alternatives and record reach, continuity, collision refusals and solve
time; show the left-arm demonstration from the modeled robot-camera viewpoint.
Do not infer reachable workspace from one seed or relax orientation silently.
[Outward elbow-swivel investigation](docs/DECISIONS_INDEX.md#decision-eda21d3d5bda) compares bounded redundant postures while retaining rigid wrist goals and inward motion.
[Selected bounded shoulder preference](docs/DECISIONS_INDEX.md#decision-7048ecd599d1)
must pass actual actuator crossing/return checks before admission.

The image should be centered vertically in the headset, with balanced unused
space above and below. Correct image alignment/placement using the measured
camera and headset transforms; do not change the working hand mapping to move
the image. [Approved operator refinement](docs/DECISIONS_INDEX.md#decision-f46fd530d7b3).

During an active grab, show one mapped controller/commanded-goal marker and one
source-time measured wrist marker per arm. Hide the redundant raw grip marker;
before acquisition, show the true grip point for green proximity. Preserve
translation gain2 and source/camera registration; distinct goal and measured
markers expose real tracking lag.

After an acknowledged B reset, release Y and freshly press it to Enable again.
Reset preserves supported Hold and restores no ordinary motion; fresh calibration,
arm acquisition and base/torso arming still apply. [Recovery clarification](docs/DECISIONS_INDEX.md#decision-e74078a0dc1a).

Ordinary teleop permits intentional contact between the modeled hand/gripper geometry and the named floor without a collision-triggered Hold for that pair. Forearm/body-floor, self/inter-arm and other modeled collision checks remain; MuJoCo contact physics and joint position/velocity/torque limits remain active. Parking uses the stricter hand-floor clearance rule. This does not add force control or unmodeled-obstacle sensing.

Parking admission requires a measured torso height that keeps the declared lowered-arm park posture clear of the modeled floor. If too low, reject parking without folding the arms, retain support and show that the torso must be raised. A valid torso stick command must settle at its operational travel endpoint without a fault caused solely by reaching that endpoint; numerical faults from contact or other causes remain diagnosed and binding. Collision Hold recovery uses held Y plus a fresh direct grab without requiring an intervening B Stop/reset. B remains independently dominant.

A completed released-Y observation may remain armed across ordinary Y-heartbeat
expiry in the same authority. It grants no operation: the next physical press
must be new, ordered, original-fresh and pass every current Enable/park gate.
Actual focus/tracking/clock/health loss, identity/Stop/reset or discontinuity
fences it. In-progress holds and held-Y recovery still require original200ms
freshness. [Decision](docs/DECISIONS_INDEX.md#decision-03232bed86d9).

One Y press cannot Enable and Disable. Release between gestures; loss of focus,
tracking, session or freshness cancels an incomplete gesture. Parking admission,
measured arrival/rest and motor-off are distinct observations. Stop or independent
health/authority loss aborts parking into supported Hold, without automatic resume.

## Specs: selected MuJoCo limits

These are simulation working limits, not hardware ratings. Other head/lift/wheel/
root bounds and exact parked joints remain in the [selected typed profiles](docs/DECISIONS_INDEX.md#decision-ee516bb0344f).

The [approved margin revision](docs/DECISIONS_INDEX.md#decision-d874493371f2) selects
the S02, S11 and S13 ceilings below prospectively. Runtime/profile and reader
updates require affected qualification before adoption. Frozen and in-flight
campaigns retain their declared criteria and original verdicts.

| Spec | Selected value or constraint |
| --- | --- |
| S01 Freshness | Original input 200 ms; coherent motor feedback at most 250 ms; actually presented capture at most 500 ms, including clock uncertainty. Check across authorized physics intervals. |
| S02 Owner/physics | Selected complete-body limits: nominal 40 ms / 25 Hz; 20 × 2 ms physics per row. Supported work p99 ≤50 ms (45 ms target); for unsegmented G4, measure it over the complete campaign. The explicitly selected [storage-recovery segmented G4](docs/G4_SEGMENTED_RESUME_DECISION_20261028.md) uses retained prefix window timings plus fresh suffix complete-cycle p99; no combined p99 claim. Retain every window’s100ms maxima and report local percentiles. The separately selected [current stream-interruption continuation](docs/LOCAL_STREAM_MARGIN_AND_G4_CONTINUATION_20261029.md) may compose135proved windows and105fresh windows after its exact dependency/event/resource audit, with the same explicit no-combined-p99/uninterrupted limit. [Timing scope and tradeoff](docs/G4_TIMING_SCOPE_20261028.md). Maximum work and start spacing ≤100ms; received-Stop recognition stays ≤65ms. [Prospective timing allowance](docs/DECISIONS_INDEX.md#decision-f74906ae1d10). Preserve original acquisition times and exact final-step/row binding. Motor-off passive scope also permits 100 ms. CPU pacing: 90% sustained share, ≤5 ms burst credit, no catch-up. Old profiles retain their declared stricter bounds; independent rest/recovery, fit and fault-margin bounds do not widen; S08 separately declares publication policy. [Decision and qualification conditions](docs/DECISIONS_INDEX.md#decision-d874493371f2). |
| S03 Joint constraints | Arm reference velocity ≤0.70 rad/s; measured velocity ≤1.2 rad/s and torque ≤100 Nm. Use model joint ranges and selected body/wheel velocity/torque caps. Report exact values and fixed floating-point comparison tolerances: reference velocity 10⁻⁹, measured velocity/torque 10⁻⁸ in their stated units. Acceleration, jerk, tracking-error and brake-profile values are tuning parameters, not additional safety guarantees. |
| S04 Body/rest | Base intent ≤0.25 m/s and ≤0.4 rad/s yaw; lift ≤0.02 m/s. Use measured rest for park, motor-off and reset admission. Keep the selected rest tolerances and 100 ms confirmation; no stop-completion deadline or travel bound is required. |
| S05 Collision detection | Modeled thresholds: arm pairs4mm, named chassis–floor only0.3mm, head–column1mm and head–neck3mm. Retain startup/ordinary Enable/park point checks. Publish newest coherent measured full state nominally every40ms to one latest-state monitor, without backlog. Ordinary pursuit needs clear coverage strictly younger than120ms from original acquisition; hazard, checker failure or stale/unavailable coverage enters supported Hold. Clear alone cannot rearm. Explicit held-Y simulation recovery suspends these collision admission/coverage gates while retaining diagnostics and all other gates. Declare pairs/exclusions. No between-sample or collision-free-braking guarantee. [Prospective120ms policy](docs/DECISIONS_INDEX.md#decision-16c94b599672), [original policy](docs/DECISIONS_INDEX.md#decision-a5388ebf7d84), [recovery exception](docs/DECISIONS_INDEX.md#decision-1432e549e62b). |
| S06 Planning/rejection | One executing generator per axis, bounded latest-target work and no backlog catch-up. Arm Cartesian targets after mapping/gain: reject translation >0.20 m or shortest orientation angle >1.5 rad from current measured wrist, and target linear speed >2.0 m/s from original samples. Validate finite values, original freshness and joint position/velocity before application; asynchronous results retain original source times and selected S01 expiry. Legacy80/60/40ms submitted-lag certificates are superseded; empirical fit/continuity remain binding. Rejection uses local Hold/SoftStop. No stopping-reserve or per-command whole-body certification is required. |
| S07 Enable/park | Enable support from a fresh valid measured state. Acknowledged park has a finite20s budget; expiry or failure aborts to supported Hold. An explicitly selected park may retain fresh presentation evidence through its exact Disable identity transition while the same operation and prior coverage remain live; original freshness and all loss fences still bind. [Decision](docs/DECISIONS_INDEX.md#decision-605101b7d16c). An explicitly selected live park may extend baseline presentation expiry only as far as exact registered local capture+500ms, original presented-action earliest+200ms and proof expiry, under the same identity/order/loss gates. [Local-capture decision](docs/DECISIONS_INDEX.md#decision-efb602f83be6). No predicted park/Enable trajectory certification is required. |
| S08 RGB/publication | 640×400 per eye; native8Mbps and operator16Mbps AVC targets. Selected cloud profile delivers unchanged packets through one authenticated bounded latest-packet HTTP stream; legacy polling remains available. The selected cohosted cloud comparison uses the previously qualified nominal25ms physical-state publication (other profiles retain their declared schedules), evaluated only on genuine advancing acquisitions. Publish changed edges when acquired, without timer-fabricated samples. The selected cloud comparison retains the latest original presented-frame witness in existing client storage and emits it with the next genuine input batch that already contains nonpriority health/Y actions, instead of standalone changed-frame requests. Preserve original shown/capture identity, action source time and expiry; no idle flush, extra queue/timer or replacement of accepted actions. Other profiles retain their declared display publication. [Selection](docs/DECISIONS_INDEX.md#decision-67d19012e2d7). Report original acquisition/publication gaps; no hard gap or acquisition rate is promised. The failed every-acquisition SDK comparison is superseded, with its original evidence retained. Original S01 expiry remains binding. [Cloud selection](docs/DECISIONS_INDEX.md#decision-b416eb73ff2c), [prior50ms policy](docs/DECISIONS_INDEX.md#decision-1255ffd4c0c3). Encoded content and decoded pixels retain distinct identities. |
| S09 Useful motion | Real-scale course: excursion ≥0.25 m and ≥80% requested span; peak ≥0.15 m/s and >1 s above 0.10 m/s. Conservative source endpoint fit <350 ms by default; remote limit is declared outbound-delay budget +350 ms, reporting network/local contributions separately. RMS ≤50 mm; 300 ms remains the default target. Fresh held-goal settling: ≤5 mm / 2° for 0.5 s within 5 s. |
| S10 Continuity | During source-proved demand ≥0.10 m/s, measured speed <20% requested lasts ≤250 ms (80 ms target) and occupies ≤3% eligible time (2% target). Require ≥2 s eligible per arm, with fixed 350 ms onset/reversal allowance. In repeated-grab G4, each accepted original fresh-grab source restarts that onset allowance; report its transition observations separately. [Decision](docs/DECISIONS_INDEX.md#decision-a512f3c94bd4). Retain every original interval and clock uncertainty. |
| S11 Local display | ≥22.5 distinct software submissions/s; p99 notice gap ≤150 ms (120 ms target); maximum ≤250 ms, including boundaries. Check complete post-ready and moving windows separately. Startup ≤20 s. These are software metrics, not Quest FPS or optical latency. |
| S12 Evidence/policies | Accounted latest-slot replacements require original identity/time/order evidence. Bounded pre-transport refusal of continuous head/body/presentation updates or redundant Boolean heartbeats requires exact original disposition/sequence proof; every new discrete edge and every accepted action/ACK still require end-to-end accounting. A refused heartbeat must match an earlier original request for the same physical edge/current authority with an eventual qualified owner ACK. Missing/unknown delivery, source mutation and unexplained drops fail. Scoped death-terminal evidence and selected health/input/display/planning exceptions remain binding in the [detail map](docs/DECISIONS_INDEX.md#decision-ee516bb0344f). They never renew motion authority or original freshness. A selected atomic handoff may preserve an intact grab already admitted by the owner using provably overlapping original TRUE-state witnesses, including unchanged tracking/grip across that exact grab identity while its client ACK is in flight. It creates no grab or motion authority; prior expiry/loss/Stop/reset fences remain irreversible. An already-live Disable-Y hold may retain continuity only for a fresh same-edge/identity successor in the current complete owned-ingress batch whose original source/proof overlaps and whose native receipt precedes the previous Y expiry. Prior cancellation/native expiry/loss/Stop/reset remains irreversible. This does not extend collision-recovery Y or its original200ms gate. [Decision](docs/DECISIONS_INDEX.md#decision-8a951ceb88cb). Selected G4 may evict checked older originals after independent online validation and durable source-bound summaries, retaining a60s raw-history target and freezing on failure; [retention limits and tradeoff](docs/DECISIONS_INDEX.md#decision-32318fc0aeab) are binding. A separate [90s recording comparison](docs/DECISIONS_INDEX.md#decision-c8848d606ae1) uses the same512MiB raw/64MiB summary bounds and does not qualify formal G4. For declared rolling G4, use its original grab/tracking/release joins, loss counters, freshness and terminal-state checks, composed with source-matched short-course all-action/ACK tests. This does not prove individual receipt of every endurance action. [Scope and tradeoff](docs/QUALIFICATION_EVIDENCE_SCOPE_20261029.md). |
| S13 Ordinary control transport | For new local simulation qualification, ordinary HTTP requests/feedback polls and ordered-WebSocket receipt/credit waits use a nominal1000ms event-loop timeout; this is not a hard real-time browser completion ceiling. Original-time admission and all S01/Stop limits remain unchanged. [Prospective margin and scoped continuation](docs/LOCAL_STREAM_MARGIN_AND_G4_CONTINUATION_20261029.md). Earlier250ms results retain their source/limits. Newest input and priority Stop remain independent of stalled ordinary traffic; queues stay bounded without catch-up. Priority Stop and clock confirmation retain150ms. The explicit cloud-push profile permits350ms for authenticated WebSocket connection startup only; legacy profiles retain150ms. No input is admitted before ready. [Startup/stream decision](docs/DECISIONS_INDEX.md#decision-fbf61c7946b1). Unknown delivery never confirms an ACK or renews original input/freshness. The selected cloud comparison may encode each original pose history once, without a second copy of its newest pose. Its explicit compact wire form must reconstruct the identical strict native window and preserve every original byte/time/order and existing queue, credit and packet limits. Legacy wire decoding remains available. [Selection](docs/DECISIONS_INDEX.md#decision-bdcedf54cbf4). The selected cloud comparison permits131,072bytes of pending serialized request bodies, retaining8credits,32,767bytes per message and65,536bytes of socket buffering. Other profiles retain65,536pending bytes. FIFO/mixed batching, original history/freshness, receipt deadlines and independent Stop stay unchanged. [Decision](docs/DECISIONS_INDEX.md#decision-f6b6c456ecfd). [Selected scope and tests](docs/DECISIONS_INDEX.md#decision-87851335fa90). Exact positive Enable ACKs may reconcile the already-authoritative owner state until500ms from their original source, with matching identity/generation and no superseding Stop/reset; this never renews200ms motion intent or acquires an arm. [Selection](docs/DECISIONS_INDEX.md#decision-eda21d3d5bda). |

**Approved prospective higher-latency MuJoCo profile; implementation and qualification pending:**
ordinary original motion intent ≤400ms; presented capture ≤1000ms; ordinary request/receipt
and Enable-confirmation waits ≤1000ms; authenticated connection startup ≤2000ms.
Only an explicitly selected profile overrides the corresponding defaults above; admission requires qualification;
apply its S01 budgets consistently to asynchronous results and park presentation deadlines.
Retain original timestamps/proof expiry, all identity fences and the200ms held-Y recovery rule.
Local feedback250ms, received-Stop65ms, joint/body limits and20s park stay unchanged.
The measured-WAN selection retains120ms ordinary collision coverage, superseding the older unimplemented80ms proposal. The separate80ms new-epoch establishment cap is unchanged. This profile remains unadmitted until affected qualification passes.
Declare network delivery/Stop-confirmation budgets separately; longer receipt waits never extend motion authority.
Qualify S06 input discontinuities separately from ordinary tracking lag; no rejection-threshold increase is selected.
Declare route-specific S08/S11 bitrate/display targets separately from the S01 image-age protection.

The selected cloud comparison profile returns authoritative ACKs through the
existing ordered control stream: at most16 originals of1200bytes per receipt,
within32767bytes, using the existing128-entry queue and one ACK consumer. HTTP
feedback polling remains independent; legacy profiles keep their ACK route.
Original request/receipt age, identity, order, Stop and motion gates remain.
After stream retirement, independent priority Stop still executes but ACK
confirmation requires a fresh session; there is no fallback consumer. Selection
is not qualification.
[Proposal and comparison](docs/DECISIONS_INDEX.md#decision-03232bed86d9).

The cohosted MuJoCo comparison may carry the complete control plane through the
existing owned IPC endpoints in the existing native worker: actions/priority
Stop, ACKs, arm intents, four-timestamp clock and measured feedback. Select either
this route or SDK data delivery per session, never both. Preserve common strict
packet validation, single producers/consumers, existing bounded queues, separate
priority handling, original times/uncertain clocks, generation/retirement/death
fences and owner authority. Owned-endpoint provenance must be explicit; it cannot
claim SDK peer/callback delivery. RGB remains on the existing SDK media path;
relevant dependency loss still fences control. No new control process, queue,
retry, timer or authority exception is selected. Requalification is required.
[Selection and comparison](docs/DECISIONS_INDEX.md#decision-141e5d2aa9c0).

The selected passive [timing observations](docs/DECISIONS_INDEX.md#decision-ef09df2c0463) refine R21/S12 diagnostics: bounded original ingress phase wall/thread/process CPU and identity-bound worker publication observations use existing record/progress mechanisms. They supply no motion authority, renew no timestamps and add no timer, queue or control wait. Missing/torn/unmatched observations stay unavailable. All acceptance bounds remain unchanged.

Rolling-only archive diagnostics may retain bounded process-local phase timings
and original stream/prefix counters in the existing terminal manifest. They add
no queue, timer, wait, durable acknowledgment or health/control authority. Missing
observations remain unavailable; exact stage labels must not claim an unmeasured
compression/fsync split. [Selection](docs/DECISIONS_INDEX.md#decision-f6753c1b5915).

R21/S12 prospectively select one bounded completed-cycle original in place of
duplicate preview/completed offers, preserving completed fields and explicit
failure incompleteness. The next selected G4 actual may add bounded browser
memory scalars through its existing test connection, without control authority
or a new periodic task. [Scope, bounds and tradeoffs](docs/DECISIONS_INDEX.md#decision-6b43753eac9d).

Selected G4 may retain original render-stage timings with completed draws>=50ms:
at most32intervals per draw, with hook/clock/overflow availability. These fields
count within existing recording caps and grant no authority. This replaces the
continuous pause trace and its separate10MiB allowance; original display/error
checks and all acceptance limits remain. [Scope](docs/DECISIONS_INDEX.md#decision-d87ad0c5a64b).

Selected rolling G4 uses512bounded journal-recording slots to absorb the observed
backlog; defaults and nonrolling profiles remain. Durable ACK ordering and all
loss, freshness, motion and resource limits stay binding. This adds recording
headroom, not a no-overflow guarantee. [Decision](docs/DECISIONS_INDEX.md#decision-999bfc6efa1c).

For subsequent rolling G4, R21/S12 select the existing lossless raw owner mode
(per-record zlib1 without outerXZ), retaining journalXZ and all original/retention
bounds. Resource observations traverse bounded child lists across all observed
tasks and report churn/missing provenance explicitly; original resource caps and
sampled, non-atomic scope remain. [Evidence and qualification](docs/DECISIONS_INDEX.md#decision-818e4359576d).

## Acceptance criteria

All applicable checks must pass for the exact declared artifact and contract.
Missing evidence is Incomplete. Verification identity follows the selected tests
and readers. Reuse a passing result only when the source, configuration,
dependencies and criteria relevant to its declared coverage remain unchanged.
Re-run affected checks after a fix; unknown impact requires broader testing.
Never relabel a failed historical run or automatically restart unaffected checks.

Cold disabled checks permit only exact measured, freshly proved passive nominal
rebases under the selected policy, with continuous measured rest and zero
force/authority/command derivatives. The [prospective reader/reuse decision](docs/DECISIONS_INDEX.md#decision-97134ebd2227)
binds this correction; all original intervals, startup bounds and gate counts remain.

| Gate | Evidence required |
| --- | --- |
| G0 | Labelled core regression including six approved F10 substitutions, plus affected subsystem groups. Selected-body preflight when model, plant, planning or configuration changes. Full regression for broad changes or uncertain impact; no blanket frozen-suite restart. [Selection policy](docs/DECISIONS_INDEX.md#decision-ef5dcdf2d2ad). |
| G1 | One realistic 32-second whole-body MuJoCo course, plus focused target-rejection, joint-constraint, modeled/inter-arm collision and local Hold/SoftStop probes. Verify existing operator controls, original freshness, timing, media and cleanup. Reuse matching unaffected evidence. Historical stopping-envelope, reserve, tracking/derivative certification and guaranteed-stop clauses are not current gates; preserve their original reports. [Current testing scope](TESTS.md). |
| G2 | Actual Quest controls, eye assignment, alignment, comfort and operator observations. |
| G3 | A declared impaired/remote cloud route with its measured behavior. |
| G4 | 30 fresh cold starts plus separately declared repetition/endurance checks. |
| G5 | Physical commissioning excluded from this authorization. |

Shared immutable decoding may remove repeated work while retaining independent
reader assertions, original reports/receipts and failure/corruption checks.
The selected Enable transition may retain only captured TRUE health across its
exact identity change, bounded by original500ms and the existing original-overlap
policy; it creates no motion/grab authority and never renews200ms source expiry.
[Scope and tests](docs/DECISIONS_INDEX.md#decision-03232bed86d9).
Current G4 prospectively selects [bounded rolling evidence](docs/DECISIONS_INDEX.md#decision-32318fc0aeab): validate every original online before eviction, retain source-bound summaries and recent originals, and freeze failures. This weakens later raw replay of older intervals; counts, duration and control limits remain unchanged. The [full-original mode](docs/DECISIONS_INDEX.md#decision-3f62ceac1d4f) remains available for its historical scope. Producer loss, incomplete validation/commits or capacity exhaustion still fail the original run. Only the explicitly selected [unchanged-source storage recovery](docs/G4_SEGMENTED_RESUME_DECISION_20261028.md) may credit fully committed windows in a separately admitted segmented result; incomplete windows and the failure tail are excluded. For new local-margin qualification and the current G4 continuation, select a finite3000ms receipt-only terminal collection budget after input stops; it emits no input, health, motion or lease renewal and still reports Incomplete if original receipts are missing. This qualification-only collection does not change any production motion deadline. For prior G4 terminal collection, explicitly bounded authenticated [receipt-only requests](docs/DECISIONS_INDEX.md#decision-fc77e61a23b3) may collect original ACKs after input stops; they carry no input or motion reference and cannot renew authority. Its one-second [resource history](docs/DECISIONS_INDEX.md#decision-834efa5bac60) permits at most7,382 observations over the declared owner/grace window; existing coverage and process/thread limits stay binding. The prospective [G4 memory budget](docs/DECISIONS_INDEX.md#decision-a01ea2894397) permits at most6GiB summed attributed-process RSS for new full-MuJoCo G4/recording diagnostics;64processes and512threads remain binding. Earlier3GiB and5GiB runs retain their failures. This allows1GiB more RSS than the prior profile; it is not a memory-leak repair or a physical deployment budget.
The nominal repeated G4 stimulus prospectively uses [torso-coherent arm targets](docs/DECISIONS_INDEX.md#decision-e55ae0d4ca98), retaining real-scale arm-relative excursion/speed, full torso/base/head motion, all continuity criteria and rejection tests. This qualifies that declared feasible-motion pattern, not continuous pursuit of every fixed-world target at every torso height.
Coverage and commands are in [TESTS.md](TESTS.md); detailed cases remain in
[TEST_MATRIX.md](docs/DECISIONS_INDEX.md#decision-a867599e7453). Current campaign selection
is in [CURRENT_CAMPAIGN.json](docs/DECISIONS_INDEX.md#decision-2acde4afe58a).
Final G1 admission requires the applicable coverage above. The later user-authorized attended development preview may run before G1; it starts disabled and supplies no G1/G2 verdict.

For R21/R22 feedback-gap diagnosis, retain original payload identity and stage-local times at the existing owner/native/gateway/stream boundaries in bounded nonblocking journals. Repeated feedback never gains freshness; no new control or scheduling authority is introduced. [Diagnostic selection](docs/DECISIONS_INDEX.md#decision-63fb4a3f42c0).

## Exclusions and unresolved decisions

- Current scope excludes physical SDK/CAN/motor/real-camera ownership, depth maps,
  operator-side robot geometry and reliance on a shared host clock.
- MuJoCo cannot qualify physical dynamics, calibration, hardware Stop, optical
  latency or WAN behavior. Hands stay unavailable until separately qualified.
- Y/X/B, head pitch, base axes and direct-stick base/torso driving are resolved choices. Remaining future
  choices are the final UI/client, declared cloud route/budgets, and physical
  camera/SDK/hand commissioning profiles; none reopens current control bindings.

[Two-cycle continuity decision](docs/DECISIONS_INDEX.md#decision-1d70a4725c57) records the authorized prospective revision and unchanged safety bounds.

[Decision provenance, superseded rules and compatibility](docs/DECISIONS_INDEX.md#decision-ee516bb0344f)
remain separate from this concise contract. Existing frozen campaigns retain
their original requirement inputs and verdicts.

[Basic collision detection and direct torso control decision](docs/DECISIONS_INDEX.md#decision-f62380a2d187) records the user-approved revision, its limits and affected verification. It supersedes certificate-based collision admission for the current minimal path; historical contracts and verdicts remain unchanged.

## Useful future features, not current requirements

- Stopping envelopes incorporating reaction delay, braking distance, tracking error
  and model uncertainty, with demonstrated Hold stopping-time/distance bounds.
- Collision-free validation of a complete motion or braking path, and live obstacle
  avoidance from camera depth.
- A qualified hardware-stop path through the eventual robot SDK/driver. MuJoCo
  software Stop does not implement or qualify the Flexiv hardware-stop path.
- Explicit collision enforcement in every future operating mode and a qualified
  stop policy for collision-checker exceptions. Current teleop reports its actual
  checker-exception behavior; it does not claim those stronger guarantees.

The October27 user separately authorizes SO101 hardware software/commissioning preparation for Skyblue at08:30EDT, governed by [SO101 requirements](docs/DECISIONS_INDEX.md#decision-b3cebf5cda38). This does not transfer Feather G0–G4 evidence or authorize physical Feather operation.

## Experimental WAN qualification

R21/R22 and G3 follow the user-selected [no-account measured-sample evaluation](docs/MEASURED_WAN_REPLAY_20261028.md): use the retained measured network samples in declared bidirectional local replays with simultaneous arms/head/base/torso, Stop, disconnect and fresh recovery. Report original RTT/jitter/probe outcomes separately from assumed cadence, directional split/capacity, application response and software presentation. Actual geographic video-loaded/IP-loss evidence remains unmeasured and is not a blocker for this selected replay scope. Preserve prior evidence, local G2/G4 and explicit profile budgets; revise further limits only prospectively with observed failures and tradeoffs.

The explicit `wan-mujoco-v1` MuJoCo profile overrides only these budgets:

| Item | WAN selection |
| --- | --- |
| Original ordinary input/state, B/reset and captured-health continuity | 400ms |
| Presented capture and operator-returned status view | 1000ms |
| Ordinary/priority/clock-confirmation request wait; exact positive B ACK reconciliation | 1000ms |
| Authenticated stream startup | 2000ms |
| Clock exchange idle; original proof lifetime | 50ms; 1s |
| Unchanged Boolean heartbeat | Nominal50ms; changed edges at next acquired sample |
| Source-endpoint trajectory best-fit delay | Below500ms; descriptive, not per-command response |
| Course continuity | At least2s eligible; at most15% low-speed time; each dip at most250ms |

Local defaults, 250ms robot-local feedback, 65ms received-Stop recognition, 120ms sampled collision coverage, 200ms explicit held-Y recovery, numerical limits and finite20s park remain unchanged. WAN park presentation uses original capture+1000ms/action+400ms, clipped by existing proof/identity/prior-coverage fences. No aborted park resumes. Larger ordinary expiry permits longer pursuit after silence; the continuity selection accepts brief slowdowns. Qualification is profile- and evidence-specific; no geographic or held-Y recovery usability is implied.


The separate `wan-mujoco-v2` profile selects500ms original ordinary input/state, B/reset and captured-health continuity and at most20% low-speed time in the realistic-motion course. Continuity still requires at least2s eligible time and no individual dip over250ms. Local continuity stays3%, WANv1 stays15%; all other WAN table budgets remain asv1, including200ms held-Y recovery,250ms local feedback,65ms received Stop and120ms collision coverage. Park action-bound freshness is500ms in this profile. Local-v1 stays200ms and frozenwan-mujoco-v1 stays400ms. This permits100ms more pursuit after input silence without adding steady-state command delay. A fresh v1 replay missed its conservative health deadline by1.533/1.557ms despite overlapping acquisitions; source uncertainty and delivery margin motivated this revision. It requires fresh profile-bound qualification; the old Fail remains. [Decision](docs/OPUS_REVIEW_DECISIONS_20261029.md).

Bounded session-event disarm diagnostics retain reason/callsite without authority. Sequence accounting may include exact original local pre-transport refusals, disjoint from received actions; unexplained gaps still fail. Earlier WAN-v2 qualification used a bounded 2.8 s passive receipt collection after acquisition stopped. New qualification uses the selected 3000 ms receipt-only event-loop budget, including when this profile is selected; no input or authority is renewed. A real ACK may retire requests already expired by their original deadlines, but late ACKs stay rejected and cannot grant authority. [Decisions, preserved failures and tests](docs/MANILA_CALIFORNIA_QUALIFICATION_20261028.md).

WANv2 continuity was revised prospectively on2026-10-29 after the return-heavy course measured16.373486%/16.339157% low-speed time, longest99.121ms, with all other normal checks passing. This accepts five additional percentage points of brief slowing; it is not a motion improvement. Preserve the original15% Fail and label the new-rules original-data reassessment separately. [Decision and tests](docs/WAN_CURRENT_COVERAGE_20261029.md).
