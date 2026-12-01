# Direct-contact solver verification — 2026-12-01

Implementation: src/ping_pong_sim/direct_contact.py. API and limitations: docs/direct-contact.md.

User objective: search racket contact directly against the original final-state target, using controller-owned predictors only. No nested launch search, no MuJoCo rollout oracle, no world-based refinement, no new net objective, no change to MuJoCo world geometry. Implemented as a standalone callable solver plus a one-way evaluation harness; the existing browser demo continues using the old pipeline unless explicitly changed in a future integration task.

Dedicated solver tests: 17 passed (unit-tests.txt). Additional determinism/contact-clock/unsupported-model/time-budget tests: 3 passed (edge-tests.txt). Full project regression: 366 passed, 11 skipped, 1 expected failure (149.73 s), including the 17 main solver tests. The 3 additional edge tests were added after that suite was collected and passed separately. See full-tests.txt, unit-tests.txt and edge-tests.txt.

Independent evaluation: evaluation.json holds all six diagnostic trials. Solver receives only incoming state and original target. Known-state initialization is explicit development instrumentation, not deployed perception. No generating witness surface is passed to the solver. Each chosen surface is executed exactly once with the unchanged MuJoCo world; errors are recorded without re-solving.

Model-reachable cases 0, 2, 4 all met every requested final-state tolerance, with predicted position residual below 1e-6 m. World position error at the original requested instant: 10.32, 9.57, 6.39 cm. Independent arbitrary cases 1, 3, 5 remained best-effort, with predicted position residuals 1.34, 2.31, 3.79 cm and world requested-time errors 35.43, 52.54, 37.33 cm. All six recorded an actual racket hit. Some world outcomes include environment collisions, which remain unmodified and visible in event logs.

This demonstrates implementation correctness on these cases and preserves the model/world discrepancy. It does not establish general success rates, real-time performance, global optimality, arm feasibility, camera-estimation quality or improvement over the previous 324-shot batch. A matched benchmark is not part of this implementation verification.

Reproduce:
- PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m pytest -q tests/test_direct_contact.py tests/test_direct_contact_edges.py
- PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python examples/direct_contact_evaluation.py --cases 6
- PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m pytest -q
