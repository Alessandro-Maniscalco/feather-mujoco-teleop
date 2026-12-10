# Manila–California replay

**Goal:** Replay the previously measured delay over the Quest operator's local TCP path.

The proxy uses the retained public TCP series and verifies the summary and each source response by SHA-256. Give it the existing `replay-plan.json`. If the measurement bundle has moved, point `--series-summary` at the original `public/series-summary.json` with its adjacent `series/` directory. The original plan and raw measurement files remain separate from the code.

1. Start the simulator with `bash run-sim.sh --attended --seconds 1800 --latency-profile wan-mujoco-v2`.
2. In a second terminal at the repo root, start the replay bridge with the private plan path.

   ```sh
   python3 tools/wan-replay/proxy_live.py --plan /path/to/replay-plan.json \
     --output "$PWD/output/replay-$(date +%Y%m%d-%H%M%S)"
   ```

3. Connect Quest Browser through the bridge on lab port `17892`. For the Mac USB route, forward Mac port `17890` to lab port `17892` and follow the [Quest connection steps](../../docs/QUEST_4310_SETUP.md#connect-the-quest).

The simulator listens on `17890` and the internal proxy on `17891`. The bridge uses loopback only and requires the attended disk reserve. `--self-test` runs a short byte-preserving echo in place of the simulator. Close the actual simulator first to free its port for that check. The replay uses recorded round-trip delays with an assumed direction split and cadence. It measures local replay behavior. Actual geographic video and control routing require separate verification.
