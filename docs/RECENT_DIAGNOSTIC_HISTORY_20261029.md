# Recent diagnostics after recorder failure

Goal: keep recent failure evidence useful when optional full-stream recording fails.

For R21/S12, keep the existing bounded recent window current after a recorder refusal or exception. Preserve exact serialized original rows, the original false return or exception, cumulative loss, successful-offer counts and all count/byte caps. Nonstreaming full archives still refuse exhaustion without eviction. Receipt text must distinguish an incomplete original stream from its usable recent window. This changes diagnostics only and grants no control, freshness or qualification authority.

The Quest WAN session `minimal-f488352cf8a84ba1a8f04288915f9ab6` exhausted optional recording; the prior append returned before updating its debug tail. The retained original failure remains incomplete. This repair cannot recover its missing history or establish the separate controller-visible image vibration's cause.

The private preimage reproduces the defect. Recorder rejection, exception, recovery, exact immutable rows and independent byte/count bounds have focused coverage in `minimal/test_recent_tail.py`; affected preview closure assertions remain in `minimal/test_cycle_recording_dedup.py`. The latter uses the retained external original fixture. Full motion gates remain separate.
