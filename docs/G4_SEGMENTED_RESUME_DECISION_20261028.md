# Segmented G4 storage recovery

**Goal:** Finish validated endurance coverage without repeating motion after a storage-only interruption.

The user explicitly directed continuation on unchanged code. For this campaign, credit only the 177 fully committed 30-second prefix windows and 63 fresh suffix windows: 7,200 moving seconds across sessions. Preserve the original failed run and all incomplete/failure intervals. This qualifies accumulated motion endurance, not uninterrupted two-hour state, memory or leak endurance. Each session starts with fresh authority.

Retain each credited window’s motion, freshness, collision, original-loss, work/start maxima and action/ACK checks. Require matching executing source, configuration, model, native artifacts and dependencies; independently verify checkpoint chains, original event joins, window boundaries and clean suffix teardown. Account for all 99 planned regrabs (50 tracking recoveries and 49 routine), 100 planned acquisitions per arm, and the additional fresh suffix startup pair separately.

The prefix retains window timing summaries but not every cycle value. Its exact complete-cycle p99 cannot be reconstructed; averaging local percentiles is invalid. Report every prefix local percentile (maximum 50.0498 ms), require the fresh suffix’s complete supported-cycle p99 ≤50 ms and all credited work/start maxima ≤100 ms. No combined 7,200-second p99 is claimed. This weakens the complete-campaign timing-evidence guarantee; original 65 ms received-Stop and 200/250/500 ms freshness limits remain unchanged. Existing G1/G3 evidence remains separately bound.

The selected composition passed independent review: 240 windows, all planned events, and 44/44 suffix checks. Suffix work p99/max was 43.503/63.329 ms; maximum start spacing was 64.786 ms. All source-bound originals, strict composer, negative controls and review receipts remain in the private qualification workspace at `post-g2-20261028/g4-segmented`; the one-off recovery harness is not shipping runtime. [Release scope](../RELEASE.md) identifies the tested implementation.

This exception applies only to this unchanged-source storage interruption. It does not regrade old runs, permit gaps or credit failed motion. Executing changes still require affected fresh qualification. Unsegmented courses retain the [complete-campaign timing policy](G4_TIMING_SCOPE_20261028.md).
