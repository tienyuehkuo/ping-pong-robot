# Pure-flight inverse solver audit

## Scope correction

The current task is **gravity + aerodynamics only**. There are no table, net,
floor or racket collisions, and no collision-based rejection or clearance
constraint. The fixed launch position, 3D launch velocity/spin and arrival time
remain the variables/inputs of the same inverse-flight problem.

The earlier [mixed-geometry audit](inverse-shot-audit.md) was incorrectly scoped.
Its table-filtered headline statistics and collision defects are not conclusions
about this pure-flight task. Historical reports remain labeled, not repurposed.

## Implementation and regression protections

- search_shot defaults to table=None; pure-flight results have no net clearance.
- InverseShotReplay passes table=None explicitly and disables MuJoCo contacts.
  Table/net/floor meshes are visual context only, not physical obstacles.
- The audit generator uses no collision simulation or geometry-based witness
  selection. Every case has geometry=false; every solve explicitly uses table=None.
- Tests cover flights through the visual net/table and below the visual floor,
  forbid collision-filter calls in default searches, assert audit call isolation,
  and time-step a ball inside the visual net with MuJoCo contacts disabled.
- Legacy geometry APIs/tests remain explicit opt-in for compatibility, outside
  the current solver/demo/audit scope. Unrelated bounce simulation is unchanged.

## Reproduce

Run on an otherwise idle host, after tests and rendering have finished:

	PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.inverse_shot_audit --samples 200 --repeats 2 --output pure-flight-audit.json

This is 200 seeded cases × 6 wall budgets (1, 5, 10, 20, 50, 200 ms) ×
2 evaluation caps (32, 512) × 2 repeats = 4,800 solves. Trial order is shuffled.
The same requests are reused across budgets/caps/repeats. Families separate
known-reachable unconstrained flights, low-altitude cross-axis flights generated
from witnesses, arbitrary six-objective requests, and partial-objective requests.
No family implies a table or contact constraint. Arbitrary requests need not be
jointly reachable and do not have pass/fail tolerances.

All six error scales vary independently. Returned-candidate checks include
speed/spin/time bounds, cost consistency, truthful target_met, and finer pure-
flight replay. Error scales remain preferences, not success thresholds. Wall
budgets are cooperative, not hard real-time deadlines. Finer replay shares the
force law, so numerical consistency is not experimental physical validation.

## Results (2026-11-30, corrected scope)

All 4,800 solves completed in a sequential 254.01 s trial loop (including
validation replay), after tests ended. Source hashes were unchanged. There
were **zero exceptions and zero checked invariant failures**. Every generated
case disabled geometry, and report metadata confirms collisions_enabled=false.

Observed latency in ms: budget → median / p95 / p99 / maximum (800 trials each):

- 1 → 3.89 / 8.10 / 12.29 / 20.32
- 5 → 6.41 / 9.33 / 13.21 / 20.69
- 10 → 11.43 / 15.06 / 18.66 / 21.66
- 20 → 21.60 / 25.35 / 28.97 / 48.75
- 50 → 51.62 / 55.08 / 58.77 / 71.14
- 200 → 200.35 / 205.64 / 209.11 / 229.93

### Problems that remain within pure flight

1. **Wall budgets remain cooperative, not hard deadlines.** Even 1 ms cannot
   fit one typical coarse+fine evaluation. Three 1 ms trials returned no candidate;
   every trial at 5–200 ms returned one. No-candidate is not infeasibility.
2. **Short-budget optimizer starvation persists without collisions.** At 20 ms
   median evaluations were 7 overall, versus 16 at 50 ms. Only 205/800 at 20 ms
   improved seed cost by more than 0.1%, versus 628/800 at 50 ms and 768/800 at
   200 ms. A finite-difference seven-variable gradient typically needs eight
   objective calls before a useful step. Only 178 starts completed over the
   entire 4,800-solve sweep.
3. **Known-reachable does not mean the solver finds it.** For low-altitude
   witness-generated flights at 20 ms, zero of 80 trials per cap met all six
   tolerances (median 6–7 evaluations). At 200 ms, cap 32 still had zero of 80;
   cap 512 achieved 17/80 and lowered median cost from 7.34 to 1.11. This is
   pure-flight optimization difficulty, not table legality or collisions.
4. **Evaluation cap matters once time allows progress.** For other reachable
   flights at 200 ms, cap 32 met every tolerance in 20/120 trials and cap 512
   in 27/120; median cost fell from 3.70 to 0.97. Arbitrary six-objective
   requests had median cost 61.90 versus 41.65; those requests have no success
   tolerances or reachability guarantee. Easy partial-objective cases must be
   reported separately rather than inflating six-objective success rates.

At 20 ms, other reachable flights met every tolerance in 6/120 (cap 32) and
10/120 (cap 512). Different caps/repeats have scheduling-dependent evaluation
counts; differences while the wall limit binds are not clean cap effects.

Finer replay agreed within 7.77e-8 m position, 1.28e-7 m/s velocity, and
2.54e-12 rad/s spin. This supports internal numerical consistency only.

### Next solver work

Improve pure-flight seeds and gradient/evaluation efficiency first. Do not add
collision logic or infer unreachable targets from short-budget failures. Faster
sensitivities or fewer repeated rollouts should be evaluated using the same
pure-flight paired-budget protocol, keeping returned-candidate verification.

Machine-readable [pure-flight summary](../audits/inverse-shot-pure-flight-summary.json)
contains per-family/budget/cap distributions, source hashes and software versions.
Raw requests, witnesses and trial rows are retained in the task artifact
inverse-shot-pure-flight-audit.json. These requests differ from the historical
mixed-geometry dataset; the two runs are **not** a paired before/after benchmark.

Fresh full repository suite after the correction: **183 passed, 7 skipped,
1 expected failure**. Docker execution remains unverified locally (unavailable).

## Follow-up fixes and paired pure-flight comparison (2026-11-30)

Two pure-flight solver fixes were implemented and evaluated on the exact same
200 seeded cases (`seed=20261130`, 6 budgets `1–200 ms`, caps `32/512`, 1 repeat
= 2,400 solves, 119.13 s total, 0 exceptions, 0 checked invariant failures,
source hashes unchanged):

1. **Physics-compensated seed:** Pre-compensate exponential spin decay
   (`ω0 = ω_target * exp(+k * t)`) and run up to 2 coarse aerodynamic shooting
   steps (`dt = max(cfg.dt, 0.01)`) on `v0` when `target.position` is present.
   Seeds are built lazily per start so expired short budgets do not waste work.
2. **Selective fine verification:** Skip `verify_dt` fine replay on exploratory
   evaluations whose coarse cost cannot improve over `best.cost` (keeping a
   2% + 1e-6 safety margin). Every returned candidate is still verified under
   `verify_dt` and `replay_error_limit`.

### Before vs. after (same 200 pure-flight cases)

- `reachable_crossing` at `20 ms / cap 32`:
  - `target_met`: `0/80 (0%)` → **`29/40 (72.5%)`**
  - median cost: `75.4` → **`0.279`**
  - median normalized `position` error: `8.37×` → **`0.52×`** (p95: `57.2×` → **`3.95×`**)
  - median normalized `speed` error: `0.83×` → **`0.036×`**
- `reachable_crossing` at `200 ms / cap 512`:
  - `target_met`: `17/80 (21.3%)` → **`39/40 (97.5%)`**
  - median evaluations: `61.5` → **`91.5`**
  - median cost: `1.11` → **`0.000315`**
  - median normalized `position` error: `0.70×` → **`0.007×`** (p95: `3.05×` → **`0.17×`**)
- `reachable_free` at `20 ms / cap 32`:
  - `target_met`: `6/120 (5.0%)` → **`35/60 (58.3%)`**
  - median cost: `75.1` → **`0.153`**
  - median normalized `position` error: `7.34×` → **`0.38×`**
- `reachable_free` at `200 ms / cap 512`:
  - `target_met`: `27/120 (22.5%)` → **`48/60 (80.0%)`**
  - median evaluations: `47.0` → **`65.5`**
  - median cost: `0.966` → **`0.00253`**
- `arbitrary_flight` at `20 ms / cap 32`:
  - median cost: `238` → **`60.2`**
  - median normalized `position` error: `8.94×` → **`0.44×`**
- Even at `1 ms` (median `3.15 ms`, max `10.31 ms` vs. prior `20.32 ms`),
  `113/400` trials met all tolerances.

Machine-readable summary:
[after-fixes summary](../audits/inverse-shot-pure-flight-after-fixes-summary.json).
