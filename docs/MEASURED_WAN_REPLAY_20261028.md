# Measured-sample WAN evaluation without cloud accounts

**Goal:** Determine usable MuJoCo behavior under retained measured RTT samples without requiring new accounts or claiming an actual loaded geographic route.

This record binds the earlier `c710d06` replay. [RELEASE.md](../RELEASE.md) describes the current follow-up; earlier results are not blanket-transferred to changed code. Evidence paths below identify the separate private archive, not files shipped in this checkout.

The user explicitly selects measured-sample replay and authorizes justified requirement revisions. This supersedes waiting for controlled geographic endpoints for the current task; original geographic measurements and their limitations remain unchanged.

Run the minimum new evidence: one whole-body course using all768clean TCP observations at an explicitly assumed accelerated25ms cadence (19.2s per cycle), then worst-observed204ms stress cases with80/20 and20/80directional delay splits. Retain10/32Mbps application capacities as assumptions. Report samples actually applied in each direction, original source joins, loaded/moving value coverage and software response. An idle slot is not credited as applied; not every duplicate observation must carry a byte. A compressed cadence preserves values/order/distribution, not the original unprovided send times or network correlation. The one16-sample previous pass remains separate.

Keep the existing400ms ordinary input/1000ms capture WAN profile, numerical constraints,65ms receivedStop,120ms sampled collision,200ms held-Y authority,250ms localfeedback and15% continuity selection. Use applicable101normal checks and focused expiry/Stop/disconnect/fresh-recovery evidence; reuse unchanged mechanisms with exact scope, not a blanket transfer. No extraG2 orG4 campaign. A failed condition is preserved and diagnosed before deciding a fix or prospective limit change. No guarantee of collision-free motion, optical response, physical behavior, actual loaded-route capacity, one-way geography or IP loss is added.

Formal actuals run serially with owned competing compute paused. Use existing frozen executing source rather than duplicate model/recording trees. Bound each run, retain failure originals and respect the8GiB evidence reserve. Small source/parser/readback tests may run independently outside formal timing windows.

Moving-Stop qualification samples the last two complete original cycles strictly before native Stop receipt, with at most100ms cycle spacing/sample age; missing coverage is Incomplete. Arm100mm/s, base150mm/s and torso-motion thresholds remain. A cycle acquired after native receipt may already contain braking and cannot prove the precondition. Preserve earlier dispatch-based verdicts and bind supplemental corrections separately.

## Fresh-session recovery coverage revision

Select before the final actual: fresh recovery must show at least100ms accumulated simultaneous original complete-cycle intervals with both wrist speeds≥0.1m/s, base≥0.15m/s, torso>0.001m/s and head>0.001rad/s, maximum100ms original cycle gaps, plus at least0.02rad measured head excursion. Credit only the conservative recovered-motion window after both exact fresh grants and before the final original Stop. The final cleanup instant need not have nonzero head speed. Cut/moving-fault trigger coverage and all numerical/freshness/Stop/terminal receipt rules remain.

V2 originals contain137headPursuit and123Hold samples in the last500ms while the target remains inside limits;89samples are below0.001rad/s. Requiring a single cleanup sample contradicts the allowed waypoint settling and adds repeated tests without proving recovery. The new rule proves recovered simultaneous motion over time but no longer promises head motion at that one instant. V1/V2/V3 reports remain unchanged. V4 also uses the existing passive receipt-only API during disabled input isolation; this creates no input or authority and prevents a stale injected packet from sharing a batch with unrelated fresh actions.

## Selected result

The no-account measured-sample G3 composition passes. All768retained TCP observations supply the25ms/19.2s replay; completed writes actually apply719outbound/760return observations overall and637/707inside the conservative motion window, spanning178–204ms in both directions. Idle observations are not credited. Separate204ms80/20 and20/80directional stress cases pass the selected normal checks. Both command and returning RGB streams traverse the proxy;10/32Mbps capacities and directional splits remain assumptions.

Three32s courses move each wrist about1.04m with0.57–0.61m/s wall peaks alongside head/base/torso. Moving RGB is23.7–24.3distinct frames/s. Input-to-drawn-motion trajectory fits are479/524/502ms for empirical/outbound-heavy/return-heavy cases; these are software fits, not per-event or optical bounds. Native received-Stop recognition is37.57/32.37/34.26ms, excluding outgoing network delay. Brief low-speed time is9.9–12.6%, maximum103.2ms, within the existing15%/250ms WAN selection. No numerical or freshness budget was widened in this follow-up.

Worst-outbound disconnect and a fresh owner/session restart establish local expiry/Hold, exact old-command refusal, fresh Enable/calibration/grabs and settled receipt accounting. The selected recovered-motion episode contains583.44ms simultaneous qualifying motion and0.09959rad head excursion. Two cut-time ACK deliveries remain unknown; no delivery or IP-loss inference is made. This is fresh restart, not same-owner automatic resume.

Original Fail verdicts are retained. The empirical normal report's only failed precondition used a completed cycle after native Stop had already arrived; source now chooses fresh complete cycles strictly before receipt. The selected recovery episode replaces only the earlier cleanup-instant head predicate. All other original checks remain binding. Earlier input-withheld and decoded-display-stall proofs are explicitly reused for unchanged expiry logic under their original symmetric replay conditions, not re-labelled204ms stress tests.

Private archive references `measured-wan-no-account-20261028/final/RESULT.md`, `measured-wan-no-account-20261028/final/QUALIFICATION.json` and `measured-wan-no-account-20261028/final/EXPIRY_REUSE.json` bind source and originals. Geographic video-loaded/IP-loss, measured bandwidth/one-way delay, WAN held-Y collision override, optical and hardware behavior remain outside this selected scope; they do not require cloud-account access to complete the selected replay task.
