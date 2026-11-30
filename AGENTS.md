# Project conventions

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
