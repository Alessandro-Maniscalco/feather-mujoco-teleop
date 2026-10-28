# Operator application structure

**Goal:** Describe the historical body application and its ownership boundaries.

This describes an older MuJoCo application retained for its helpers and tests.
See the [source map](../STRUCTURE.md) for the current staged preview and
[requirements](../REQUIREMENTS_and_SPECS.md) for the current controls and authority.

| Boundary | Responsibility |
| --- | --- |
| session.py,body_entry.py | Exact launch/input integrity, explicit legacy/guarded-target factory, certificate/native pins, one complete-body owner and observed Stop-to-rest shutdown. Persistent attended preview requires its exact parent identity. |
| session_data.py,body_recovery.py | Owned data-component recovery and generation fencing. Reconnect cannot restore held grabs or old targets. |
| body_recording.py,recording.py | Original physics/owner/action/native journals. Guard snapshots are captured before actuation and serialized afterward; bounded incident summaries link complete original intervals, cells and brake programs. Separate disk writers never grant authority. |
| input_pins.py,lifetime helpers | Source/configuration/dependency binding and exact owned teardown; no foreign service cleanup. |
| Candidate operator/camera and tools/browser_actions.py | Browser view, input and action adapters shared by the staged path. |
| Candidate control transport | Bounded ordered WebSocket for ordinary inputs; exact native feedback on ordered receipts plus independent HTTP Stop and feedback polling. Original identity, uncertainty and freshness govern admission. |

The historical complete-body path modeled 20 position axes plus three wheel
drives. Its qualification and launch modes do not automatically apply to the
modified staged preview.

[REALISM.md](REALISM.md) names model/camera/SDK assumptions and physical gaps.
Actual wearer alignment/comfort, optical latency, WAN and physical commissioning
are not supplied by a synthetic browser course. See [current status](../docs/DECISIONS_INDEX.md#decision-6c33a3943990).

Standalone historical probes, generators and readers are retained in the original project, outside this source boundary.
