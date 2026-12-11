# Feather Linear 4310 simulation

**Goal:** Describe the simulated grippers, controller mapping and practice handoff.

Use the standard parallel grippers Feather sells on the existing C-Arm 03 robot model. [Feather's builder](https://feather.dev/build) specifies 95 mm of travel. The [Feather SDK 0.2.3](https://pypi.org/project/feathersdk/0.2.3/) configures I2RT linear grippers with DM4310 motors and names the `linear_4310` profile. The model uses [I2RT's pinned MJCF and meshes](https://github.com/i2rt-robotics/i2rt/tree/120c3c81400171174604e503943f8d1ebc891058/i2rt/robot_models/gripper/linear_4310). Both retained wrist mounts are local CAD derivations.

A released index trigger commands 95 mm, a half press commands 47.5 mm, and a full press commands zero nominal gap. The grippers use independent position targets with finite force and speed. No trigger value, lost authority, expired input, or Stop freezes the affected target at the measured width. After Enable and calibration, fresh tracked input can move each jaw. The side grips still control arm clutching.

The sim commands a full jaw stroke in one second and caps head-follow pan and tilt at 0.5 rad/s. The gripper timing is a simulation setting. Feather and I2RT publish the stroke, and matching the hardware's travel time requires a measurement of the actual gripper.

The blue dots follow the controller control points while held or released. Grips drive the centers between the distal jaw tips. Outside a close two-handed approach, 10 cm of control-point travel gives 20 cm in MuJoCo with the calibrated stereo baseline. Wrist rotation remains relative to the grab. Release brakes that arm while its blue dot continues to track the controller. [Movement requirements](../REQUIREMENTS_and_SPECS.md#linear-4310-movement-baseline)

## Bringing the jaws together

WebXR reports a grip pose for placing an object in the hand and a separate
pointing ray. Feather estimates the nose of a recognized Touch Plus controller
by rotating a fixed local offset with the grip pose. The offset is approximately
49 mm forward, 19 mm down and 6 mm to the appropriate side, from the registry's
shell mesh in grip coordinates. Acquisition, blue dots and motion use the
same point. Other profiles retain their configured grip point. The shell model
gives a starting estimate for physical controllers, covers and how the operator
holds them. [WebXR grip space](https://www.w3.org/TR/webxr/#dom-xrinputsource-gripspace) · [Touch Plus profile assets](https://github.com/immersive-web/webxr-input-profiles/tree/main/packages/assets/profiles/meta-quest-touch-plus)

When recognized Touch Plus controllers point toward each other, both mapped
noses can coincide at contact. The sideways compression eases out in this
posture. A side-by-side approach still uses the previous lateral correction and
preserves height and depth stagger. IK and physical contact determine where the
measured jaws settle. The optional [baton practice scene](QUEST_4310_SETUP.md#practice-picking-up-and-passing-a-baton)
allows intentional distal tip contact and adds the pickup target.

Other options for smaller objects or different controllers include calibrating
an orientation-dependent fingertip offset for each controller, adding a deliberate
handoff control that holds the donor target while the receiver closes the gap,
and using object pose and grasp feedback to guide both jaws. The offset needs
a physical calibration. A handoff control gives the operator explicit control
over the assist. Object-aware guidance needs a task scene with observable
objects and verified grasp contact. [Bimanual assistance and self-handover research](https://graphics.cs.wisc.edu/Papers/2019/RMGH19/19_ScienceRobotics_preprint.pdf)

The simulated body matches the main base, tower, shoulder, arm and head outlines in [Feather's reference drawings](https://feather.dev/technology). The CAD uses plain gray surfaces and simplified exterior details. The I2RT housings and triangular fingers use dark materials to match [Feather's store photo](https://order.feather.dev/products/standard-grippers-pair). The retained wrist mount and simulated actuation do not establish a physical fit or grip-force rating.

The [computer setup guide](QUEST_4310_SETUP.md) shows how to build the model and connect a Quest. The focused native tests exercise measured openings, asymmetric input, expired input, and Stop during travel. The browser test checks that analog triggers and their original timestamps survive the control wire.
