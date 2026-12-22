> **Scope correction (2026-11-30): the original audit below was out of scope.**
> The task is pure flight, not collision filtering. Its mixed-geometry headline
> statistics must not be presented as pure-flight solver performance. They remain
> here only as historical evidence. The current audit CLI uses table=None for
> every solve and every witness, and never calls collision simulation. A new
> [pure-flight report](pure-flight-audit.md) supersedes these results.

# Inverse-shot statistical audit (2026-11-30)

## Reproduce

Run sequentially on an otherwise idle host; concurrent tests/replays contaminate
latency. Wall time is cooperative, not a hard deadline. The raw JSON includes
every request, witness, launch, seed cost, result, fine replay, software versions,
and start/end source hashes. Time budgets change the search result even with a
fixed random seed; do not expect bitwise deterministic timing outcomes.

	source .venv/bin/activate
	PYTHONPATH=src python -m ping_pong_sim.experiments.flight.inverse_shot_audit --samples 200 --repeats 2 --output audit-before.json
	PYTHONPATH=src python -m ping_pong_sim.experiments.flight.inverse_shot_world_audit --input audit-before.json --output world-before.json

The CLI accepts --budgets-ms, --evaluation-caps, --seed and --repeats. The routine
pytest suite separately exercises seeded random requests at 1/5/20/100 ms and
checks bounds, score consistency and truthful success status. Avoid asserting
portable latency percentiles in CI.

## Baseline design

4,800 sequential solves: 200 cases × 6 budgets (1, 5, 10, 20, 50, 200 ms) ×
2 evaluation caps (32, 512) × 2 repeats, with randomized trial order. Seed
20261130. 60 known-reachable free-space cases, 40 known-reachable table cases,
60 arbitrary six-objective table requests, 40 partial-objective table requests.
Scales vary independently over a factor of ~25. Known-reachable targets were
constructed from stored contact-free witness trajectories. Arbitrary requests
have no feasibility guarantee and no success tolerances; best_effort is expected.

Solver/forward/audit hashes were unchanged throughout the baseline. Baseline
trial loop took 330.59 s including validation replay. Zero exceptions and zero
**checked** invariant failures; the independent adversarial probes nevertheless
found real bugs. Random sampling is not proof of correctness.

## Timing: budget is not latency

Each line gives budget → observed median / p95 / p99 / maximum latency (ms),
800 trials per line:

- 1 → 6.22 / 18.15 / 26.07 / 120.08
- 5 → 7.53 / 18.31 / 25.91 / 70.83
- 10 → 12.55 / 20.19 / 33.41 / 97.24
- 20 → 22.77 / 31.33 / 39.82 / 103.15
- 50 → 52.73 / 60.94 / 68.46 / 95.08
- 200 → 201.78 / 211.33 / 223.41 / 279.05

All 1–20 ms trials overran their nominal budget; 796/800 at 50 ms and 576/800
at 200 ms did too. One evaluation includes coarse integration, fine integration,
and another geometry integration, and cannot be interrupted by the cooperative
budget. Shared-host scheduling contributes to outliers; these are measured host
results, not a hardware-independent or hard real-time guarantee.

## Quality and search starvation

At 20 ms / cap 32:

- Reachable free: 120/120 returned candidates; 4/120 met every tolerance;
  41/120 improved seed cost by more than 0.1%; median 5 evaluations.
- Reachable table: 76/80 returned candidates; **0/80** met every tolerance;
  **0/80** improved seed cost by more than 0.1%; median 3 evaluations.
- Arbitrary table: 110/120 returned candidates; 3/120 meaningfully improved
  seed cost; median 3 evaluations. Do not call other cases infeasible.
- Partial table: 74/80 returned candidates; 30/80 meaningfully improved seed
  cost; median 6 evaluations. This easier family must not inflate full-task rates.

At 200 ms, reachable-table candidates rose to 80/80, but still 0/80 met all
six tolerances for **either** cap. Median cost was 7.28 (cap 32) versus 6.19
(cap 512), compared with 85.11 at 20 ms. For reachable free space, cap 512
raised target_met from 15/120 to 40/120 and lowered median cost from 5.51 to
1.63. Cap 512 helps when cap 32 binds, not when time expires first.

Only 104 starts completed across all 4,800 solves. No full-objective table trial
completed even its first SLSQP start. A numerical 7-variable gradient typically
needs eight objective calls before a useful update; short budgets often expire
mid-gradient. Apparent improvements smaller than 0.1% are intentionally excluded
from seed-improvement counts. Repeats/caps under time limits can take different
numbers of evaluations; small non-monotonic quality changes are not evidence of
a deterministic budget/cap bug.

## Correctness counterexamples and fixes

Seven failing regression cases were reproduced before the fix; the nearby
non-colliding control already passed.

- Parallel descent at x=0 or ±0.01 could pass through the net and report
  target_met. Added conservative swept-segment checks against a ball-expanded
  net box, including configured clearance. Box expansion is conservative near
  corners, and within-step curvature remains a numerical approximation.
- Out-of-norm warm starts were component-clipped, still violating radial speed/
  spin bounds and wasting tiny evaluation budgets. Radially project warm seeds.
- Event-time slack accepted an endpoint 0.4 micrometers below the floor. Added
  endpoint floor/table penetration checks with 1 nm numerical spatial slack.
- Wrong runtime goal types silently broadcast scalar positions or use
  unnormalized direction vectors. Validate target goal classes before search.

These fixes do **not** resolve short-budget optimizer starvation. A follow-up
solver improvement should prioritize better inverse-physics seeds, cheaper
sensitivities/analytic gradients, and separating exploratory cost evaluation
from candidate verification without weakening returned-candidate checks. For a
hard deadline, use bounded computation or a real deadline-aware execution path;
merely setting wall_time_s smaller is insufficient.

## Validation scope

Finer replay at 0.25 ms agreed with returned arrivals within 6.92e-8 m position,
1.32e-7 m/s velocity and 1.48e-12 rad/s spin in the baseline. This strongly
supports internal numerical consistency, **not** physical correctness: it uses
the same force law. MuJoCo replay deliberately selects the worst-cost candidate
per table family / 20-or-200-ms budget / cap stratum (12 cases), not an unbiased
success-rate sample. Its report includes actual contacts and world-frame spin.

Machine-readable baseline summaries: [audits/inverse-shot-baseline-summary.json](../audits/inverse-shot-baseline-summary.json).
Raw per-trial files are retained as task artifacts rather than committing a
large generated dataset. Docker test selection includes the new tests; Docker
execution itself is unverified on the audit host (Docker unavailable).

### Independent MuJoCo replay outcome

All 12 selected replays (six distinct request IDs, with repeated budget/cap
strata) completed with no ball contacts before arrival. Maximum discrepancies
from the free-flight predictor were 0.0941 mm position, 4.20e-5 m/s velocity,
and 8.24e-6 rad/s spin. Thus these poor target matches are search-quality
failures, not a large predictor-versus-engine discrepancy. This deliberately
selected small sample cannot establish a population contact-error rate.
Detailed measurements: [world replay report](../audits/inverse-shot-world-before.json).

## Post-fix paired check

An additional 800 solves reused all 200 cases at 20/200 ms and caps 32/512,
one repeat. They ran after the complete pytest suite and MuJoCo replays ended,
not concurrently. No exceptions, checked invariant failures, or source changes.
Comparison below uses only baseline repeat 0 (400 matched trials per budget).

- 20 ms: median / p95 latency changed from 22.92 / 30.70 to 23.34 / 32.10 ms.
  Candidates stayed 380/400 and target_met stayed 4/400. Median evaluations
  fell from 4 to 3. Paired median latency increase: 0.29 ms.
- 200 ms: median / p95 changed from 201.65 / 210.88 to 202.75 / 218.05 ms.
  Candidates fell from 398/400 to 387/400; target_met stayed 29/400. Median
  evaluations fell from 32 to 29. Paired median latency increase: 1.61 ms.
- Known-reachable table targets still had zero fully successful solves. At
  200 ms, median cost worsened to 17.62 (cap 32) / 27.79 (cap 512), from
  baseline repeat-0 values that can be inspected in the raw trial data.
  The new trajectory recording and conservative geometry guard consume
  more of the same wall budget; **the correctness patch is not a speed fix**.
  A one-repeat shared-host comparison does not isolate causal overhead exactly.

For all 11 newly missing 200 ms candidate rows (seven distinct request IDs),
replaying the saved baseline candidate as a one-evaluation warm start under
the fixed solver still accepted it; none intersected the conservative net box.
These losses therefore demonstrate search starvation, not stricter rejection
of those saved candidates. Restoring throughput is an explicit follow-up.

The regression tests establish the concrete correctness fixes; the randomized
post-fix data exposes their throughput tradeoff rather than hiding it. Keeping
truthful best_effort/no_valid_candidate results is preferable to weakening
collision verification to improve a headline success rate.

[Post-fix machine-readable summary](../audits/inverse-shot-after-summary.json).
Fresh complete repository verification: **178 passed, 7 skipped, 1 expected
failure**, including the new randomized, adversarial and replay-selection tests.
