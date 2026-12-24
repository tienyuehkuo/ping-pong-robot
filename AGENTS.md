# Project conventions

## Human-readable, maintainable code

Apply `docs/architecture/function-design.md` and `docs/architecture/readability-maintenance.md` across runtime
code, demos, experiments, examples, tests and browser tooling. Use meaningful names
and cohesive operation stages with explicit dependencies and mutation ownership.
Group parameters only when they form a real concept. Keep coherent numerical
formulas together; avoid trivial forwarding helpers and generic context bags.
Run `python -m ruff format --check src tests examples`. Separate mechanical layout
from structural changes, preserve public contracts and numerical ordering, and
verify behavior without weakening existing tests or browser acceptance criteria.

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

## Gazebo native-only dynamics (Joseph, 2026-12-24)

Gazebo world physics must use native Gazebo systems and engine material settings.
Do not add custom drag/Magnus/torque laws or contact-response callbacks to the
Gazebo integration plugin. That plugin may only manage explicit initial
launch/reset commands and evaluator telemetry. The current native-only scene
is ballistic: aerodynamic drag, Magnus lift and aerodynamic spin decay are
absent. Report these limitations; do not disguise an aircraft/airfoil model as
validated sphere aerodynamics. Keep native bounce/contact/flight acceptance
independent of controller predictions. This applies to Gazebo simulation,
not a rewrite of offline MuJoCo models or controller-owned prediction math.

## Canonical table contact (Joseph, 2026-12-09)

The explicit request to fix inconsistent demo physics authorizes replacing the
RGB scene's accidental default ball-table contact with the shared versioned
world profile. This is a global model correction, never per-shot fitting to a
controller outcome. Keep the net, aerodynamics and frozen racket calibration
unchanged. All production table experiments must use WORLD_PROFILE and its
contact-resolution timestep; test-only rebound materials must not substitute
for the production scene. Report numerical validation separately from physical
material calibration. Historical alternatives must export their deviations.

## Visual simulation comparisons

For solver comparisons, preserve the existing incoming-ball interception demo: incoming ball → moving-racket collision → outgoing flight. A saved outgoing-flight viewer is a separate benchmark tool, not a substitute. Compare both methods on the same incoming state and target in two simultaneously visible native views with shared clock, camera, pause/scrub/replay and playback speed. A solver toggle or side-by-side numeric cards alone is not a side-by-side playback comparison; adding the full interaction must preserve simultaneous playback.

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

For inverse-contact demos, Joseph requires an actually stepped MuJoCo sphere–moving-racket interaction, not analytical state substitution. Display incoming, simulated outgoing and requested outgoing paths plus visibly moving racket and ball. Native-frame buffering is acceptable, but browser animation must play continuously with requestAnimationFrame, not 500 ms image polling. Verify distinct displayed frame progression, pause/scrub/replay, contact occurrence, and independent simulated versus predicted outputs. HTTP200 or one rendered screenshot is not animation acceptance. Rally playback tests must play through the exact final frame and show both directions plus the last outgoing landing/contact; a few initial frames and a scrub do not establish full playthrough. Keep playback completion separate from physical multi-round reliability.

### Timing / closed-loop scope (Joseph, 2026-12-08)

Excluding racket limits means excluding reach/joint/speed/acceleration constraints,
NOT excluding moving-racket execution, physical contact or outgoing observation.
A timing-only contact-point overlay is a diagnostic baseline, never completion
of camera → estimate → return plan → racket → collision → outgoing RGB.
Keep simulation/render overhead separate from the virtual real-time clock;
charge measured controller computation and configured delays before execution.

Joseph did not request a delay-ignored comparison (2026-12-08). Do not promote
self-added diagnostic baselines into the main closed-loop demo or treat them as
a user requirement. The main viewer is one camera-driven timing-aware return;
legacy comparison traces may remain internal for regression compatibility.

### Preserve camera flight history (Joseph, 2026-12-12)

Newer camera frames do not make older, unprocessed frames obsolete. Retain every
unique delivered frame and its original capture timestamp; delayed/reordered
arrival must not silently discard flight measurements. Keep completed history
in chronological capture order for causal solver snapshots. Coalesce redundant
solver requests only, never camera images or observations. Surface processing
backlog and late commands honestly rather than using a latest-frame replacement
policy. This finite-batch guarantee is not an indefinite-stream memory bound.

### Timing-dependent physical tests

Do not assert that the timestamp-ignored baseline must miss: finite racket
geometry can still hit, and measured runtimes change selected plans across hosts.
Use fixed modeled costs only in functional test fixtures, retain measured timing
in the running demo, and cover controlled hit/miss geometries separately.
For receive execution, contact count or legal-bounce ordering alone is insufficient:
check activation overlap/penetration, outgoing direction and velocity, and actual
target error separately from predictor error. A generous regression bound must
never be reported as meeting the user target tolerance.
Receive opportunities are selected spatially near the receiving end edge; derive
their deadlines from predicted arrival, without a fixed acquisition-horizon floor.
When allowing early strokes, close prerecorded no-racket acquisition causally at
commitment, preserve every earlier captured frame, and exclude later captures
from processing and export. Incoming-table coverage alone is not controller
interception or return-quality acceptance.
Lesson: Mac Docker build failed on this invalid assertion, 2026-12-08.

## Repository hygiene

Keep runnable Python experiment tooling in ping_pong_sim.experiments, invoked
with python -m; do not add root-level experiment scripts or sys.path workarounds.
Put browser/report verification in tools/validation. Runtime assets belong in
package data, not generated reports. Keep logs, render frames, duplicate formats
and trajectory dumps in ignored reports/ or results/; retain only explicitly
curated reports and small reproducibility fixtures in Git. Preserve raw runs
locally or in release artifacts; do not delete them during cleanup. Document new
entrypoints in docs and keep the Docker demo runnable from an installed wheel.

### Canonical-only organization (Joseph, 2026-12-08)

- Browser/server/render integration lives only under `ping_pong_sim.demos`. Use canonical imports and CLI paths; do not add flat forwarding modules, sys.modules aliases or compatibility copies. Core algorithms live in domain packages (`physics`, `perception`, `estimation`, `planning`, `control`). Native worlds and execution live in `simulation`; deterministic inputs in `scenarios`; shared scoring in `evaluation`. These packages must not import demo or offline experiment modules.
- Container packaging (Joseph, 2026-12-09): after consolidating to one application, keep the actual `Dockerfile` and `compose.yaml` in the repository root. Launch with `docker compose up --build`, build context `.`. This supersedes the earlier nested `docker/` organization. Do not add duplicate recipes, symlinks, include wrappers or per-demo Compose files.
- `README.md` is the only root README. Detailed guides belong in `docs/demos/`, with one catalog and a research index. Update links instead of leaving redirect READMEs.
- Update all code, test, console, Docker and documentation references together when moving files. Verify installed-wheel imports and canonical CLI entrypoints, Compose configurations and native/browser regression. Configuration validation is not Docker build/run proof.
