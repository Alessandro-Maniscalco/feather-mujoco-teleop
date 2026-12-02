# Feather Linear 4310 simulation

Use the standard parallel grippers Feather sells on the existing C-Arm 03 robot model. [Feather's builder](https://feather.dev/build) specifies 95 mm of travel. The [Feather SDK 0.2.3](https://pypi.org/project/feathersdk/0.2.3/) configures I2RT linear grippers with DM4310 motors and names the `linear_4310` profile. The model uses [I2RT's pinned MJCF and meshes](https://github.com/i2rt-robotics/i2rt/tree/120c3c81400171174604e503943f8d1ebc891058/i2rt/robot_models/gripper/linear_4310). Both retained wrist mounts are local CAD derivations.

A released index trigger commands 95 mm, a half press commands 47.5 mm, and a full press commands zero nominal gap. The grippers use independent position targets with finite force and speed. No trigger value, lost authority, expired input, or Stop freezes the affected target at the measured width. After Enable and calibration, fresh tracked input can move each jaw. The side grips still control arm clutching.

While a wrist is engaged, its acquisition sphere disappears and the sole blue target dot follows the tracked controller grip. The wrist target starts at the measured pose at engagement and follows controller displacement at 1:1 scale, preserving the wrist's starting position at grab. The six RGB axes are hidden from the simulation camera. The tool frames remain available for control.

The simulated body matches the main base, tower, shoulder, arm and head outlines in [Feather's reference drawings](https://feather.dev/technology). The CAD uses plain gray surfaces and simplified exterior details. The I2RT housings and triangular fingers use dark materials to match [Feather's store photo](https://order.feather.dev/products/standard-grippers-pair). The retained wrist mount and simulated actuation do not establish a physical fit or grip-force rating.

The [computer setup guide](QUEST_4310_SETUP.md) shows how to build the model and connect a Quest. The focused native tests exercise measured openings, asymmetric input, expired input, and Stop during travel. The browser test checks that analog triggers and their original timestamps survive the control wire.
