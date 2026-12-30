# Function design and readability

Functions should expose a recognizable operation, make their dependencies and
side effects visible, and keep substantial implementation stages independently
understandable. A helper with one caller is useful when its name explains a
business rule, numerical stage, or ownership boundary.

## Refactoring boundaries

- **Concurrent scheduling:** run_concurrent remains the public entry point.
  A private scheduler owns a run's history, pending work and revision counters.
  Its run loop dispatches named event handlers; callbacks receive private input
  snapshots and publish copied results through the worker queue. Coalescing
  numerical requests must never discard camera observations.
- **Bearing estimation:** keep observation preparation, initialization, objective
  evaluation, optimization and fit diagnostics recognizable. Priors describe
  measurements or assumptions; an initial state is an optimizer seed. Robust
  bearing refinement must not downweight quadratic prior terms.
- **Inverse-shot search:** candidate scoring, fine replay/geometry verification
  and seed generation have different responsibilities. Search budgets, early
  termination and timestep-dependent caches remain explicit in the search owner.
- **Forward flight:** event localization preserves net/target/table/floor ordering
  and cooldown behavior. Response handling preserves pre-/post-impact states.
  Refactoring must not change physics, numerical tolerances or the world profile.
- **Physical demo assembly:** replay annotation, outgoing-observation annotation
  and execution summaries are separate operations. Annotation helpers mutate the
  supplied replay events; summary calculation reads its inputs. Predicted and
  independently simulated target errors remain separate export fields.

Existing public signatures and report schemas are preserved by this refactor.
In particular, a long-standing entry-point signature may remain wider than its
internal helpers. Avoid replacing explicit arguments with an unstructured
dictionary or a catch-all context merely to shorten a signature. Internal
records should group a meaningful concept with a clear lifecycle.

## Project-wide maintenance

Apply these boundaries to runtime modules, demos, experiments, examples, tests and
browser tooling. See [readability maintenance](readability-maintenance.md) for the
pinned formatter, additional workflow boundaries and verification commands.

## Review checklist

- Can the top-level workflow be understood without reading each helper?
- Does each helper name explain a substantial operation?
- Are mutable state ownership, units and failure behavior explicit?
- Do parameter objects represent cohesive concepts?
- Are numerical order, budgets, cache lifetime and causal availability preserved?
- Can calculations and policies be tested without rendering or network access?

There is no mandatory function-length limit. Keep cohesive numerical formulas
together; avoid trivial forwarding wrappers and unnecessary abstraction layers.

## Verification

Use the normal test suite and the focused contracts in
tests/integration/demos/test_readable_pipeline_stages.py. These check modeled scheduler timing,
per-run history ownership, completion-time replay visibility, physical summary
semantics and synthetic batch assembly without rendering. Existing numerical,
process-lane, provisional-publication and refresh tests remain unchanged.
The refined-crossing regression in tests/unit/physics/test_flight_event_design.py guards
event cooldown ownership and the optional trajectory result contract.

For a behavior-preserving scheduling change, also compare deterministic runs
against the pre-change source, including full jobs, updates, traces, metrics and
queue history. Wall-clock timestamps from actual concurrent execution naturally
vary; modeled timing fixtures provide reproducible equality checks.

Native rendering/browser acceptance and Docker execution are separate checks;
passing headless unit tests does not establish either.
