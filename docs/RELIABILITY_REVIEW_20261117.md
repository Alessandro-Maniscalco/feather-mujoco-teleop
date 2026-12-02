# Feather teleop reliability review

**Goal:** Improve the wearer-tested Quest stack with small, reproducible fixes and define what remains before a deployment claim.

The rollback baseline is the exact `c6c15a4` operator stack with its Linux 6.8.0-147 compatibility pin and the measured Manila–California replay. The user confirmed it worked on their Quest 3S. The isolated review starts at private main `c5d9199`, which adds qualification tooling and documentation over those executing files. Keep the matching original launch, asset hashes and wearer evidence separate from any candidate verdict.

## Comparison and decisions

- Keep authority and expiry in the plant owner, with explicit Disabled, Hold, Stop, Park and Reset behavior. The ROS 2 control manager provides a useful comparison for lifecycle boundaries, deactivation on controller errors and periodicity diagnostics. Feather adds the original-input, observed-state and acknowledged-enable gates selected in its requirements. [ros2_control Controller Manager](https://control.ros.org/rolling/doc/ros2_control/controller_manager/doc/userdoc.html)
- Keep stereo video and immersive head/hand tracking. Open-TeleVision demonstrates this operator model on physical research robots. Feather also binds the presented eye pair and wrist markers to the original capture and measured geometry. [Open-TeleVision paper](https://arxiv.org/abs/2407.01512)
- Treat immersive setup as a distinct state. After the user requests a WebXR session, wait for the renderer and reference space before publishing it to the input loop. End the acquired session on setup failure and retract its reference-space listener on end. [WebXR session lifecycle](https://www.w3.org/TR/webxr/#xrsession)
- Keep ordered acknowledgments and an independent Stop path. WebRTC provides channel ordering, retransmission and observability options worth measuring on a real two-endpoint link. The USB setup already uses native LiveKit on the host and a separate browser route for commands and frames. Changing transport requires evidence for original freshness, queue bounds and Stop independence. [WebRTC data channels](https://www.w3.org/TR/webrtc/#peer-to-peer-data-api)

## Fixes in the isolated candidate

1. A newer B press or explicit Stop prevents a late Reset acknowledgment from clearing local Stop. The authenticated acknowledgment still updates the owner stamp. Positive Reset without a newer Stop continues to work even if a released-B heartbeat was acquired in the meantime.
2. The browser validates startup before creating a control owner. A transient HTTP or response failure can recover within five attempts. Persistent failure tells the operator to reload.
3. Concurrent VR entry is suppressed. A failed renderer or reference-space setup releases only its own session and offers retry. XR callbacks before successful attachment cannot publish input.
4. When an encoder or journal diagnostic fails during view shutdown, the remaining owned resources are still closed and the original error is reported.

## Evidence boundary

Use [TESTS.md](../TESTS.md) to run the fast browser group and supported G0 selection. The control regression uses the real Python authority peer. The XR setup regressions exercise the application's handlers with controlled session events. These tests complement the prior wearer's acceptance of the original source.

The next affected live check is the existing 32-second MuJoCo course over an owned impaired route. After a candidate passes that check, exercise enter, exit and re-enter on the Quest, plus Stop followed by Reset. Separately, a real Philippines–California route with simultaneous stereo video and controlled loss is needed for deployment evidence. Measure on the actual robot before claiming physical stop behavior or permitting physical commissioning. See [requirements and gates](../REQUIREMENTS_and_SPECS.md).

The retained elbow report needs a trial that records through first right-arm pursuit before changing posture logic. A session rejoin that cannot reopen its decoder and a locally inherited Stop with no owner confirmation deserve separate tests before changing those transitions.
