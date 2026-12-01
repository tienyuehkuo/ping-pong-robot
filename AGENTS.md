# Project conventions

## Controller / world boundary (Joseph, 2026-12-01)

MuJoCo represents the external physical world, not the controller's imagination.
Controller search must use its own contact/flight predictors, never MuJoCo
trial rollouts, privileged world state, or per-shot refinement against world
execution. Independent evaluation may inspect world truth explicitly as test
instrumentation, not feed it back into the current search. Keep the world
(including the net) unchanged. Net-aware planning is deferred while developing
contact-to-final-target accuracy; do not add net-clearance objectives or remove
the net to improve metrics. Distinguish pure predicted flight from actual
world contacts in reports.

## Visual simulation comparisons

Joseph expects contact-comparison demos to use actual MuJoCo-rendered environments,
not a schematic browser canvas presented as an equivalent experience. Show full
incoming and outgoing trajectories, including while paused, with shared camera
framing and synchronized time. The browser can display buffered native frames.

Keep predicted visual replay explicitly distinct from independently simulated
MuJoCo dynamics. Never feed predictor results into the comparison simulation to
make them agree. Replay bodies/trajectory overlays must not affect physics.
Do not describe MuJoCo as experimentally validated physical ground truth.

Verify both numerical independence and actual rendering/browser controls. Report
skipped rendering tests and untested Docker execution honestly. Preserve the
pure-flight solver's collision-free scope when adding contact demos.

### Interaction playback acceptance

For inverse-contact demos, Joseph requires an actually stepped MuJoCo sphere–moving-racket interaction, not analytical state substitution. Display incoming, simulated outgoing and requested outgoing paths plus visibly moving racket and ball. Native-frame buffering is acceptable, but browser animation must play continuously with requestAnimationFrame, not 500 ms image polling. Verify distinct displayed frame progression, pause/scrub/replay, contact occurrence, and independent simulated versus predicted outputs. HTTP200 or one rendered screenshot is not animation acceptance.
