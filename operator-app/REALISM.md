# Simulation and SDK parity

**Goal:** Distinguish inspected SDK semantics from simulation and hardware claims.

[Requirements/specs](../REQUIREMENTS_and_SPECS.md) define behavior; [STATUS.md](../docs/DECISIONS_INDEX.md#decision-6c33a3943990)
links current exact motion,timing,image and qualification evidence. This application
controls MuJoCo actuators only. No depth map or physical SDK/CAN/camera owner is
used. Original remote clocks and measured RGB capture geometry remain explicit;
robot-local motion authority is independent of the eventual cloud operator link.

Controller grip-point proximity acquires the measured wrist sphere. Translation
gain is2;rotation gain1. Arm release brakes/Holds with support. X adjusts view and
future acquisition alignment while preserving an active grab. Y enables support
from the down pose; fresh head pitch remains gravity-referenced. The left stick
drives robot-relative forward/back/turn without L3 after current-authority neutral
arming; right-stick vertical drives lift without R3 after its own neutral observation. Three-second Y Disable admits
one finite20s park,then observed rest and actuator disable. B separately latches
Stop. Unsupported hands remain unavailable. Actual Quest button,sign,alignment
and comfort observations remain G2.

The forward camera follows the inspected Feather source's nominal ZED X wide
reference:head-local(0,-0.031315,0.0556)m,120mm stereo baseline and scaled
1920×1200,fx=fy=737ray model. Current raster is640×400 per eye. Origin/rotation
use measured capture/head/base transforms under neck/base/lift motion. Source
baseline,headset IPD and controller gain are separate scales. These nominal
source values do not establish device-specific lens/extrinsic calibration,
exposure,hardware identity or optical delay.

Current arm reference velocity is0.70rad/s; measured velocity and torque limits
are1.2rad/s and100Nm. The4rad/s²/160rad/s³ reference settings shape motion,
without additional stopping guarantees. Base intent caps are0.25m/s and0.4rad/s;
lift0.02m/s. These are simulation working values, not hardware ratings. Native
MuJoCo actuation checks advancing measurements and joint limits every2ms;
post-initialization qpos writes do not actuate motion.

The inspected SDK replaces arm target slots in a persistent Ruckig generator,
with Time synchronization across an arm's joints. The native MuJoCo executor follows
those semantics: replacement preserves current position, velocity and acceleration;
no second executing smoother or target backlog is added. SDK arm updates are
nominally 50 Hz; this owner admits inputs on a 40 ms cycle and integrates guarded
2 ms intervals. That timing difference remains explicit and needs measurement.

SDK `freeze` targets measured position and reseeds measured position/velocity with
zero acceleration. Its blocking disable homes before motor-off. Neither implements
the required B Stop or grip release: the simulation retains local
deceleration, support and deliberate recovery, without guaranteed stop time/distance. SDK neck position registers and
queued torso commands also differ from the simulation's explicit jerk-limited
head/lift generators. [Inspected command/Stop audit](../docs/DECISIONS_INDEX.md#decision-979bd3ba8386).

One latest-state process checks modeled/environment/interarm collision snapshots
outside the actuator loop. Original80ms clear coverage gates pursuit; intermediate
states may be skipped, and collisions between checks or during braking remain
possible. Hazard, checker failure or stale coverage requests supported Hold.
Later clear does not automatically rearm. No live depth or obstacle avoidance is
used. [Selected collision policy](../docs/DECISIONS_INDEX.md#decision-a5388ebf7d84).
The former region, stopping-containment and wheel-reaction scratch policies are
preserved reference implementations and are absent from the active owner.

SDK navigation shares +Xforward,+Yleft,CCW in SI. The SDK torso command uses
mm/s;a future adapter must convert m/s×1000. Nominal CAD parity does not commission
the SDK's different lens offset or neck-yaw sign. Gateway retirement fences
queued input without waiting for entered calls;it proves neither remote ACK nor
transport flush. [Inspected source and remaining differences](../docs/DECISIONS_INDEX.md#decision-420a506b6a0f).

The active base follows inspected SDK non-strict swerve semantics: steer toward the requested module headings while projecting drive speed onto measured headings. A persistent3-axis velocity generator accepts changing forward/turn mixtures without a forced full stop; the native executor preserves q/v/a on replacement and retains local expiry/Stop. Numerical limits are unchanged. The previous stop-before-steering/proportional policy remains preserved. [Current actual motion and qualification](../docs/DECISIONS_INDEX.md#decision-9f6bfc1dc67e).

Native8Mbps/operator16Mbps AVC are configured targets. Desktop software display
submissions do not prove Quest detail,FPS or optical latency. A browser app wrapper
retains the browser engine;native media/input or larger raster/bitrate choices
need matched quality,age and timing evidence. G1local dynamics/workflows,G2Quest,
G3impaired/cloud routes,G4endurance and excluded physicalG5 remain distinct.
