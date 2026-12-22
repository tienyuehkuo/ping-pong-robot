# Maintaining readable project code

The function-design standard applies to runtime modules, demos, experiment tools,
examples, tests and browser/validation code. Read [function design](function-design.md)
for operation and ownership boundaries.

## Python layout

Install the pinned development formatter without changing runtime dependencies:

```sh
python -m pip install -e ".[test,dev]"
python -m ruff format --check src tests examples
```

Use `python -m ruff format src tests examples` when editing Python. The shared
configuration expands compressed statements and keeps a consistent 100-column
layout and quote style. It is not a substitute for meaningful operation names,
good dependency boundaries or reviewing numerical formulas.

The project-wide layout commit was checked against merged main by comparing
location-independent Python syntax trees: all 260 tracked Python files matched.
Existing tests received layout changes only; their assertions and behavior were
not rewritten. Keep mechanical formatting separate from structural changes when
possible so reviewers can inspect each independently.

## Operation boundaries

- **Controller callbacks:** prepare per-camera observation streams without mutating
  scheduler history; keep receive prediction/correction and fitted-curve export
  separate from persistent lane state and timing measurement.
- **Multi-view estimation:** choose compatible accepted-fit/checkpoint seeds as an
  explicit operation. Validate positive observation ranges before evaluating
  geometry-only covariance. Priors must not conceal rank loss. Keep optimizer
  caches, callback counters, interruption and publication policy with the owner.
- **Contact search:** one shot-coordinate record owns the shared frame and velocity
  scale. Seed generation and verified-candidate acceptance are separate operations.
  Budget accounting and incumbent mutation remain inside the search owner.
- **Lab recordings:** generation dispatch, applicability/deviation statements, actual
  world-profile selection and bounded record retention have named owners. Deep-copy
  configuration before generation; keep native resources out of exported batches.
- **Study aggregation:** read and validate paired shards before writing consolidated
  results. Separate statistics, interpretation and rendering. Retain failed solves,
  original local indices, variant ordering and deterministic bootstrap seeds. Never
  rewrite raw shard data during aggregation.
- **Browser controls:** restore saved fields, apply experiment policy, then restore
  playback controls in that order. Existing bootstrap hooks, DOM IDs, storage keys,
  URL semantics and native replay behavior remain contracts.

Long numerical kernels can remain cohesive; function length alone does not justify
splitting a formula. Short explicit test scenarios and single-purpose validation
scripts do not need abstraction merely to resemble runtime architecture. Descriptive
Cartesian coordinates and standard mathematical symbols remain appropriate inside
a recognizable formula.

## Scope and deliberately unchanged material

Python layout covers the runtime package, all experiment modules, tests and the
evaluation example. Deeper stage refactors target workflows that previously mixed
distinct responsibilities. Already-cohesive numerical kernels and small operations
retain their algorithms. This is not a claim that every function needs a rewrite.

Browser assets are runtime package data. Several page-mounting hooks and tests
depend on literal source fragments; avoid blindly reformatting all HTML/JavaScript.
The shared restoration workflow has explicit stages and an independent unit test.
Other viewer scripts and existing browser acceptance assertions retain their logic.
Do not substitute source-string checks or DOM mocks for native playback acceptance.

Recorded datasets, curated historical reports, binary assets, raw local runs,
container recipes and physical/world profiles are not readability-refactor inputs.
Source-code fingerprints naturally change when source layout changes; preserve
fingerprint algorithms and provenance schemas.

## Verification

```sh
python -m pytest -q tests/integration/demos/test_readability_stages.py
npm --prefix tools/validation run test:unit
python -m pytest -q
```

The new Python contracts cover input ownership, curve policy, receive diagnostics,
seed precedence, geometry validity, coordinate round-trips, recording retention and
temporary-directory report generation. The JavaScript unit test covers shared
restoration with experiment/research modes, custom/invalid rates and absent optional
controls. It requires Node.js and no installed browser dependencies.

For structural changes, compare deterministic outputs with the pre-change source,
including diagnostics, counters and artifacts. Isolate measured clocks and cooperative
wall-time budgets when establishing equivalence. Use temporary synthetic shards,
not existing report directories, for report regression checks.

Run full suites in clean Git worktrees when ignored generated reports affect layout
checks. Preserve local reports and investigate failures against unchanged main. Never
weaken acceptance criteria to make a refactor pass. Native rendering, actual browser
playback and Docker execution remain separate validation gates.
