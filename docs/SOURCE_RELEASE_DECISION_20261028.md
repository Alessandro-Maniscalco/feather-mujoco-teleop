# Source release boundary

**Goal:** Make new source-release recordings reproducible without private planning files, while preserving their actual provenance.

New `minimal-qualification-inputs-v2` manifests bind the included current requirements, historical decision index/digest catalog, executing sources and artifacts, and the loaded model/configuration bytes. They explicitly do not reproduce the archived decision contents. Missing or changed loaded inputs reject recording setup. Existing v1 recordings and their original dependencies remain unchanged.

The export omits standalone historical probes and audits after dependency review; the original project retains them. Active recording helpers and current qualification tools remain. Test repairs preserve original rejection limits and incomplete-recording rejection; absent historical replays are reported as skips, never passes.

This changes recording provenance and the available historical CLI surface, not motion authority, controls, freshness, collision policy or numerical limits. Reuse evidence only for unchanged relevant dependencies; a new inventory alone transfers no qualification. The source export excludes generated binaries, robot assets and captured sessions. Publication and physical deployment are separate actions.
