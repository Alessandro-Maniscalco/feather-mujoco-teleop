# How this teleoperation stack works

**Goal:** explain the current MuJoCo implementation and what its measurements mean.

The Quest browser supplies the operator's intent. A robot-local owner decides whether that intent is current and authorized, two IK workers solve the arms, and one local executor follows the resulting references. A separate collision worker checks measured configurations. MuJoCo supplies the simulated robot dynamics and camera images. The same control vocabulary is intended for a future SDK adapter; this repository does not operate physical Feather or SO101 hardware.

```mermaid
flowchart LR
  Q[Quest head, controllers and sticks] --> T[Authenticated control transport]
  T --> O[Robot-local authority owner]
  O --> IK[Two arm IK workers]
  IK --> E[Local executing generator]
  O --> E
  E --> M[MuJoCo measured plant]
  M --> C[Latest-state collision worker]
  C --> O
  M --> V[Robot camera capture and video]
  V --> Q
```

## Input and the view

The app samples head pose, controller grip poses, sticks and buttons. Arm acquisition uses the controller's control point near the displayed measured robot wrist. The relative mapping uses a fresh grab anchor, translation gain 2 and rotation gain 1. The Linear 4310 preview instead maps position through the inverse of the displayed stereo transform to the jaw-tip center in robot-base coordinates. It keeps rotation relative to the grab. Its blue dots show the controller control points, including the shell nose offset for Touch Plus. The live stereo image shows where the measured jaws reached. Close side-by-side approaches can adjust lateral target spacing before conversion to the robot base. [Linear 4310 handoff](FEATHER_LINEAR_4310.md#bringing-the-jaws-together) · [WebXR grip space](https://www.w3.org/TR/webxr/#dom-xrinputsource-gripspace)

Pitch is referenced to gravity, so looking down stays looking down. Fresh head input smoothly drives the simulated neck. X adjusts alignment repeatedly, including during an active grab, while preserving the grab basis and continuous neck motion. Image placement uses camera/head transforms independently of the working hand mapping. Captured images carry their original camera, base and wrist geometry rather than being relabelled as current on arrival.

A collision-Hold UI hint previously threw before XR acquisition and drawing when controllers were tracked. The current callback contains presentation errors, retracts the failed frame's presentation witness, and continues independent input/Stop acquisition and drawing. Offline callback tests cover the defect. Direct optical confirmation of the reported shaking remains pending.

## Operator controls

| Input | Current action |
| --- | --- |
| Fresh Y while disabled | Enable support after its ACK; the camera stays down until fresh head input. Initial X is unnecessary. |
| X | Recenter alignment, including while grabbing, without changing the active grab basis. |
| Side grip | Acquire that arm by direct wrist proximity; release brakes/Holds it. |
| Left stick | Robot-relative forward/back and left/right turning, without L3. |
| Right-stick vertical | Raise/lower the torso, without R3. |
| B | Latched global Stop. A gated fresh 2 s hold/release can request reset after releasing B; reset restores no motion. |
| Hold Y and freshly grab | Explicit simulation collision recovery; release Y restores normal collision enforcement. It cannot clear B Stop or stale/numerical faults. |
| Fresh Y hold while enabled, without recovery acquisition | At 3 s latch one validated finite park, then remain disabled until fresh Enable. Parking is rejected if torso height cannot keep the lowered arms clear. |

Each stick must first be centered in the current authority; starting with a deflected stick cannot restart motion. Centering brakes its motion. Index-trigger hand closure is currently unqualified/unavailable. [The current requirements](../REQUIREMENTS_and_SPECS.md) define exact guards and exclusions.

## Local ownership and execution

Every input keeps its original source identity and time, including clock uncertainty. The owner checks session/generation, authority, tracking, feedback, video and freshness. An ACK acknowledges its original action; arrival never renews an old reference. Reconnect does not silently restore motion.

Two bounded IK processes solve the newest valid arm targets. They cannot actuate the robot. Late, invalid, unreachable or excessive targets are rejected. Head, base and torso use their direct local reference paths. A single executing generator per axis produces the reference followed by the native MuJoCo adapter; there is no second executing smoother or per-command whole-motion collision certificate.

The nominal owner period is 40 ms, with twenty measured 2 ms physics intervals per complete row. Joint position, velocity and modeled effort checks remain active. The executor applies current authority and original expiry while following references. Rejected/stale references cause local Hold; selected faults cause SoftStop. These behaviors do not establish a guaranteed stopping time/distance or a hardware emergency stop.

Ordinary commands and receipts use an ordered bounded WebSocket; priority HTTP Stop is independent. Queues and credits are bounded, with newest-slot pose replacement rather than an unbounded backlog. Replaceable updates can be skipped only under the declared accounting policy. Stop still depends on local scheduling; a future physical driver needs its separate hardware-stop path.

## Collision detection

A separate worker repeatedly consumes the newest coherent measured state, including both arms, neck, torso and base. It finishes its current check and then takes the newest state, skipping intermediate snapshots. Its result retains the checked state's original time. Missing/late/failed coverage or detected collision leads to the declared local Hold behavior; ordinary coverage may be at most 120 ms old.

This is sampled detection against modeled geometry, including between arms. It neither certifies the full commanded path nor senses unmodeled obstacles through depth. Ordinary hand/gripper contact with the named floor is permitted; forearm/body-floor and other modeled checks remain. Explicit held-Y recovery suspends collision/coverage enforcement only under its separate fresh manual authority, with numerical constraints and Stop still active. It is an escape mode, not a safe-path planner.

## Timing and cloud operation

| Quantity | Selected value or observed result |
| --- | --- |
| Owner and physics |40ms nominal;20×2ms physics |
| Owner qualification |Supported work p99≤50ms; work/start maxima≤100ms |
| Original motion input |Local: 200 ms; WAN v2: 500 ms; held Y: 200 ms |
| Local feedback and video |250ms /500ms original-age limits |
| Ordinary receipt wait |Nominal1000ms event-loop timeout; never a motion lease |
| Priority/clock requests |150ms nominal timeout |
| Received native Stop recognition |65ms criterion; fresh local conservative bound1.078ms |
| Fresh local supported work |p99: 24.699 ms; maximum: 33.939 ms |
| G4 suffix supported work |p99: 44.983 ms; maximum: 63.970 ms |
| Public TCP network RTT |Mean: 185.992 ms; p50/p95/p99: 184/200/201 ms |
| Selected WAN software response fits |Approximately 496–509 ms input-to-completed-draw; optical latency unmeasured |

Network RTT is only the round trip through the network. Visible response also includes command delivery, IK, local scheduling/dynamics, camera capture/encoding, returning video, decoding and display. The software fits above are descriptive trajectory alignment, not per-event bounds or headset scanout.

The no-account tests replay retained 768 TCP samples and declared asymmetric splits with actual command/ACK/video traffic through the local application route. Directional split, accelerated cadence and capacities are assumptions. The public probes do not establish IP-layer packet loss or a geographically video-loaded cloud route. Robot-local expiry and Stop remain necessary when a future real WAN stalls or disconnects.

## Tests and retained evidence

G1 combines a realistic whole-body course with affected component/fault checks. G2 is the user's accepted wearer test and is never requested again. G3 covers declared network impairment and recovery. G4 covers cold starts and repetition/endurance. Current G4 uses 135+105 validated windows across two sessions, not uninterrupted two-hour operation; it has no exact combined p99.

The rolling G4 recorder retains recent raw history with durable source-bound summaries after online validation and freezes a failure's tail. That uses less disk than retaining every full-session original, at the cost of later rechecking evicted intervals. The endurance event join covers grab/tracking/release; broader all-action assurance comes from the source-matched short courses and is not a per-action endurance claim. [Release evidence](../RELEASE.md), [evidence scope](QUALIFICATION_EVIDENCE_SCOPE_20261029.md) and [developer checks](../TESTS.md) keep those limits explicit. Raw failures, robot assets and private review/qualification data stay outside GitHub.
