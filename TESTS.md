# Developer checks

**Goal:** Run the supported development checks in a source-only checkout, with explicit prerequisites and evidence limits.

## Quick Node checks

Run the browser startup, XR input and lifecycle, owner identity, video decoding,
latency and Stop-status checks without a headset, robot assets, or Python:

```sh
bash run-current-tests.sh --browser-core
```

From the repository root, these synthetic tests require Node.js but no robot assets or installed project dependencies:

```sh
node --test minimal/test_qualification_terminal_drain.mjs \
  minimal/park_readiness.test.mjs minimal/park_admission_fixture.test.mjs \
  minimal/park_operation_guard.test.mjs minimal/course_authority_guard.test.mjs
```

They exercise receipt collection and qualification workflow guards; they do not start a browser or owner.

## Supported development selection

Complete the Linux setup in [README.md](README.md), including the pinned external model and collision assets, the Python environment, Node dependencies and native driver build. From the repository root:

```sh
bash run-current-tests.sh --preflight
bash run-current-tests.sh
```

[run-current-tests.sh](run-current-tests.sh) checks its interpreter, imports, selected test files, model manifest, native driver and browser dependency before running the Python files in [CURRENT_TESTS.txt](CURRENT_TESTS.txt) and its listed Node tests. The `--preflight` option performs setup checks only. Both commands create a fresh temporary output directory and print its path; the full run writes `python.log` and `node.log` there and returns a failure if either group fails. Set `TMPDIR` to choose the parent directory.

The full selection includes the browser core and the actual Python owner peer for wire and authority changes. Set `TELEOP_TEST_PYTHON` to an absolute path to a compatible interpreter to reuse an existing environment. The import checks still require the selected checkout's source.

Preflight also creates the ignored synthetic `neck-follow/candidate/operator/camera/test/control-wire-fixtures.json` if absent and builds the ignored owner-polynomial artifact if both build files are absent. Existing partial builds fail preflight; the builder does not overwrite existing artifacts. The script sets the required test output paths and Python module paths for this checkout. Some checks use MuJoCo and local workers or loopback sockets; the selection does not operate a robot.

Read the pytest and Node summaries, including skips. Some historical cases require private original recordings or fixtures and skip when those originals are absent; a skip is not a pass for that historical case. Malformed supplied fixtures and missing required dependencies remain errors. Other historical tests in the tree are outside this selection.

## Scope

These checks are development evidence for the checked-out source and configured dependencies. They do not by themselves establish a live Quest session, geographic WAN behavior, optical latency, physical operation or qualification. The `wan-mujoco-v2` profile is a separate explicit simulation selection; local defaults and held-Y recovery limits remain distinct. See [REQUIREMENTS_and_SPECS.md](REQUIREMENTS_and_SPECS.md) for the selected behavior and [STRUCTURE.md](STRUCTURE.md) for the execution path.

## Suggested Quest acceptance course

Run this course after changing Quest tracking, transport or the simulation
owner. Start a fresh Disabled preview using the [Quest setup](docs/QUEST_4310_SETUP.md#same-wi-fi).
Confirm advancing stereo video, a current clock proof and owner feedback from
the same session before entering VR.

1. With the headset on, press **Enter VR**. Release both grips, center the sticks
   and press **Y** once. Verify Enable and initial alignment. Move each
   controller to its own displayed jaw-tip center and squeeze its side grip.
   Move and rotate each wrist independently, then move both together. Release
   and reacquire each side. The measured tips should follow, and a released
   side should brake while its blue dot follows the controller.
2. Squeeze each index trigger separately and together. Verify intermediate
   widths and reopening. Look left, right, up and down. Use right-stick
   vertical to lift the torso and the left stick to drive and turn.
3. Bring the controller shells together without crossing your hands, with one
   jaw slightly higher and forward. Compare the blue dots, jaw targets and
   measured jaw tips. For an object-transfer trial, use a scene with a graspable
   object. Verify that the receiving jaw closes on it, the donor opens, and
   the receiver can lift it clear of the donor without dropping it. Record
   the physical controller spacing, jaw-tip spacing and any IK or collision
   refusal. Close together with empty jaws is a tracking check.
4. Test tracking loss, release and **B Stop**. Check measured rest and verify
   that a new grip or Y press alone cannot clear a latched Stop. Test recovery
   from a network interruption with a fresh disarmed session and fresh Y.

### December 11, 2026 MacBook and Quest verification

On commit `d57ba59`, the MacBook ran MuJoCo and the Quest 3S ran its own browser,
GPU and compositor. The automated driver used Meta IWER 2.9.2 native override.
It installed the override before page load through the Quest's USB DevTools
connection, kept the controller axes finite, and clicked the normal **Enter VR**
button. The application traffic used encrypted Wireless debugging over Wi-Fi
for the Wi-Fi trials. [Meta native override](https://meta-quest.github.io/immersive-web-emulation-runtime/api/native-webxr-override.html)

- Pressed Y for 150 ms, waited for calibration, placed both synthetic grip
  points on the measured jaw markers, and squeezed both side grips. Ran 150 s
  with 20 mm sinusoidal XR lift and up to 0.05 rad of wrist yaw. Sampled video
  visibility, frame advancement, Enable and both grants about every 55 ms.
  Recorded 2,583 samples, 3,414 new frames and no sampled blackouts, unintended
  disarms or lost grants. The longest observed new-frame gap was 279 ms.
- Repeated for 30 s with three-axis translation (13, 21 and 13 mm amplitudes)
  and three-axis rotation (0.07, 0.08 and 0.06 rad). Then withdrew left tracking
  and checked that its grant was revoked. Restored tracking and released both
  grips. Verified both grippers, yaw and pitch, lift, drive, turn, and B Stop
  at measured rest using the simulator's recorded body positions.
- On desktop IWER, added 55 ms of browser network latency and dropped 20
  individual GETs across frame, clock, control and session reads during 65 s
  of held wrist motion. All 3,909 draws stayed visible and both grabs and Enable
  remained valid. A subsequent 3.2 s offline interval revoked both grips.
  Video returned inside VR, and a fresh Y enabled and calibrated the new session.
- Removed the override after testing. Alessandro then reported that the
  wearer-driven teleop worked and identified a remaining handoff gap when the
  controller shells met. The automated motion courses above used empty jaws.

**Suggested troubleshooting.** Sometimes the right fix is to loosen a
requirement that reflects a convenience assumption. For handoff, relax the
one-to-one visual spacing locally while both jaws are grabbed, then measure
the resulting jaw separation and check ordinary motion and release again.
Keep tracking freshness, explicit Enable, Stop, joint limits and collision
checks as pass criteria.

The deterministic browser mapping and stereo registration checks use this command.

```sh
node --test neck-follow/candidate/operator/camera/test/controller-mapping.test.mjs \
  neck-follow/candidate/operator/camera/test/gravity-view-placement.test.mjs
```

### Handoff mapping comparison

Compared the original and revised browser bundles in separate fresh MacBook
MuJoCo previews. Desktop IWER supplied the same input sequence. After Enable
and bilateral acquisition, commanded the left jaw to a 30 mm opening and
left the right jaw open. Staged the jaw tips 520 mm apart sideways in base
coordinates. The left target was 545 mm forward and 505 mm high; the right
target was 455 mm forward and 575 mm high, rotated −1.2 rad about its tool
axis. Over 30 input updates spaced 65 ms apart, brought the raw lateral
input from 520 to 240 mm in MuJoCo coordinates. The latter represents a
120 mm controller-origin gap at the 2:1 stereo scale. Held that input for
20 updates, read the measured jaw-tip positions, and sent B Stop.

| Mapping | Lateral target | Measured lateral gap | Measured 3D gap |
| --- | ---: | ---: | ---: |
| Original | 176 mm | 176 mm | 195 mm |
| Lateral handoff correction | 105 mm | 105 mm | 155 mm |

Both runs kept the two grips and reached measured Stop. The revised mapping
kept 70 mm of vertical and 90 mm of fore-aft target stagger. A third run
raised the old all-axis correction cap from 20 to 47.5 mm. The calculated
end target was 89 mm laterally with only 26 mm of height and 33 mm of
fore-aft stagger. The collision monitor stopped that run at a measured
131 mm lateral gap. The lateral correction was selected to keep the
room the operator created for the gripper bodies. These runs measured jaw
positioning with an empty workspace.

The earlier detailed guide is retained verbatim in Git at `41a7d96:TESTS.md` and in the private qualification archive. Its commands and results describe their original inputs; this checkout uses the supported selection above.

## Touch Plus endpoints and baton practice

To verify the mapping, rotate two Touch Plus grip poses to face each other and
place their shell nose estimates at the same point. The deterministic
`controller-mapping.test.mjs` case checks that the registered tip targets meet
while the grip origins remain 98 mm apart and on their own sides.

Run the [baton practice preview](docs/QUEST_4310_SETUP.md#practice-picking-up-and-passing-a-baton)
with `--tracking-diagnostics` to record the baton height, handle positions,
actual contacts and which jaw holds the anti-slip constraint. With fresh
Enable and both arms acquired, raise the torso about 40 mm, approach the
orange handle from above, and close with the left index trigger. Lift the
baton off the stand. Approach the yellow handle with the right jaw open and
close it. Open the donor once both receiving jaws touch. Verify that
the baton is above the pedestal with both receiving jaws in contact and no donor
contact. Compare the measured result with both input grip origins to verify
that each controller stayed on its own side.

An earlier December 11 desktop WebXR replay with the former flat pads transferred the baton left to right at
639 mm above the floor. After the left jaw opened, the right jaw carried it
145 mm sideways and retained both pad contacts. The controller origins were
218 mm apart sideways at transfer and at least 126 mm apart throughout the
course. B Stop reached measured rest. A higher transfer held the baton in
the right jaw, but the follow-on carry reached an arm joint reserve. Use the
lower transfer posture for this course.

The practice anti-slip constraint is applied only after contact with both
original jaws and a fresh closing command. The initial pedestal contact and the
inactive grasp constraints are covered by `minimal/test_handoff_practice.py`.

## Directional self-collision in practice mode

For a focused check, aim both simulated controllers inward from clear poses
until the native guard blocks the reference. Keep both side grips squeezed
and keep commanding inward briefly. Confirm the wrists stay on their own
sides and both grants remain active. Move the controllers outward without
Y and confirm both wrists follow. Press B and verify measured rest.

The December 11 desktop WebXR replay blocked 34 self-collision references
and completed that retreat without fault, disarm or regrip. The separate
640×400 baton replay made contact with the prop, passed it between the jaws
and completed the 145 mm carry at measured Stop. The native regression in
`minimal/test_directional_self_collision.py` checks blocking before impact,
retreat while already overlapping, and continued motion of the unaffected group.

The actual Quest Browser ran two 45 s Wi-Fi movement courses with native
WebXR and IWER-supplied wrist input. The 640×400 profile advanced 527 frames
and the 480×300 profile advanced 561 frames. The largest observed interval
between new frames was 290 ms at 640 and 175 ms at 480. Both profiles kept
both grips, completed B Stop, and had zero sampled blackouts or stale views.
Practice uses 480×300 for sharper frames than 320×200 with smaller gaps in
this comparison.

### Floor and holder contact regression

A wearer floor contact drove the `TwC` torso slide to 31.9 mm/s against its
30 mm/s measured-speed limit. The shared native MuJoCo profile raises that cap to
180 mm/s. The stand uses the original contact settings, and physics runs
without the holder-specific rebound adjustment.

`minimal/test_handoff_practice.py` starts the torso near its lower end and
the right jaw 75 mm above the floor. It drives the jaw toward a target
38 mm below the floor, then retreats to 120 mm above it. The native replay
faulted at 41.7 mm/s with the old cap. With the new cap, it reached 118.4 mm/s,
retained physical floor contact during the press, and cleared the floor.
A separate replay pushed the left jaw into the rigid holder three times and
backed away after each contact. The lift peaked at 56.3 mm/s with no fault.
The configuration test also verifies that the ordinary Wi-Fi preview and
the base MuJoCo configuration both load the 180 mm/s cap.

### Joint stops, bare jaws and fault restart

A later wearer run reached the lower torso stop. At the first
`body_joint_position` fault, the nearby sample read −575.35 mm against the
−575.15 mm source limit. The preview now settles small integration overruns
within the joint's declared reserve at the hard stop, cancelling only
outward velocity. The native regression checks the corrected overrun and
verifies that a large out-of-range state still faults.

Desktop WebXR repeated the baton transfer using the original CAD jaws.
Both receiving jaws touched before the donor opened, and the receiver
carried the baton 145 mm clear. B Stop reached measured rest. The synthetic
controller origins stayed at least 124 mm apart sideways.

To test restart, inject a numerical fault after Enable in an isolated
preview. Verify a short Y tap leaves the fault in place. Hold Y for three
seconds while the authenticated controller link is live and verify that a
fresh simulation session starts inside VR. Keep holding Y and confirm it
stays Disabled. Release Y and confirm that a fresh press can enable it.
