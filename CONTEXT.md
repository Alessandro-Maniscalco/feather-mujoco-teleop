# Teleoperation context

**Goal:** Give a new contributor a map of the current source and its boundaries.

This is the private source-only Feather MuJoCo teleoperation stack. The operator uses a Quest browser to control simulated arms, head, base and torso. Robot-local authority validates input, controls motion and monitors modeled collisions. The simulation starts disabled. See [how it works](docs/HOW_IT_WORKS.md) and [structure](STRUCTURE.md) for the execution path, and [requirements](REQUIREMENTS_and_SPECS.md) for controls and limits.

The model and collision assets, private recordings, historical fixtures and SO101 hardware owner are not included. See [README](README.md) for setup and asset prerequisites. Sampled modeled collision detection does not certify a collision-free trajectory or stopping distance. MuJoCo results do not establish physical robot readiness.

[Release](RELEASE.md) and [status](STATUS.md) describe the scope of recorded qualification. Detailed historical evidence and the original local orchestration registry are private and external; links to their decision index do not supply the underlying recordings. Use [tests](TESTS.md) for available checks. Use the [orchestrator prompt](orchestrator-prompt.md), [worker prompt](sub-agent-prompt.md) and [assignment log](sub-agents.md) for future work.
