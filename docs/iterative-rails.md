# Latest-input iteration rails

Select **Latest-input iteration loops** in the return demo (`iterative_rails=true`). This is a separate, default-off experiment, not the earlier fixed-input `persistent_rails` mode.

```mermaid
flowchart LR
  C[All delivered RGB frames] --> D[Lossless FIFO detection]
  D --> H[Full capture-time-sorted observation history]
  H --> E[Flight worker: read latest full history]
  E --> F[Re-score retained candidate, one bounded numerical step]
  F -->|retain candidate; next iteration| E
  F -->|validated current result| M[Latest accepted flight revision]
  M --> R[Return-hit worker: read latest accepted flight]
  R --> S[Re-score retained racket candidate, one bounded numerical step]
  S -->|retain candidate; next iteration| R
  S --> V[Current-revision validation]
  V --> K[Command/reaction delay and fixed commitment]
```

## Contract

- Two long-lived numerical workers are submitted once. Each owns its numerical session; the scheduler does not resubmit individual iterations.
- Every iteration reads the newest full upstream snapshot available at that boundary. A snapshot stays immutable during that one step.
- A changed input does not discard a compatible retained candidate. Its old score is not evidence: it must be evaluated against the current input. A physical segment change still resets incompatible state.
- Retaining a candidate is not permission to execute it. A new accepted flight fit revokes the old return command while the return-hit worker revalidates its retained candidate. Actual bounce/safety holds remain authoritative.
- The return worker consumes the **latest accepted flight estimate**, not raw camera observations that the flight worker has not fitted yet. New raw frames alone do not cancel that return work.
- Converged workers wait for changed input. Safeguards cap steps at 16 per upstream revision and 128 per lane, and prevent starting steps after the command/reaction deadline. These are cooperative boundaries, not hard preemption.
- Public SciPy one-step calls retain the numerical candidate, not private Hessian/trust-region internals. A numerical iteration can still require multiple objective evaluations and validation rollouts.
- Protected detection uses a prewarmed RGB process and best-effort affinity separation, not reserved CPUs. All frame history remains retained.

## Reading the processing plot

- Filled colored dots mark results actually accepted downstream, at acceptance time.
- Red crosses mark rejected/unpublishable results, at their emission/end time. They did not pass downstream.
- Amber diamonds/arrows identify safety holds, not usable flight estimates.
- Blue arrows are processed observations becoming available to the flight rail. They do not promise that a new fit is already available.
- Flight-to-return arrows identify accepted flight revisions. Return-to-command arrows identify accepted return plans; late solutions are labelled late.
- Transport/result handling and configured extra delay are shown separately from measured image processing.
- Tooltips identify the source, status, and exact handoff time. A callback emission is not the same event as scheduler acceptance.

## Verification

[Measured eight-run comparison and limitations](reports/iterative-rails-20261212.md): 3/4 committed swings but 0/4 contacts for latest-input loops, versus 3/4 contacts for slices. Keep the new mode experimental.

Scheduler contract tests: `python -m pytest -q tests/test_iterative_pipeline.py`.
Timeline semantics: `node tools/validation/verify_timeline_publications.cjs`.
Browser acceptance: `RAIL_MODE=iterative_rails DEMO_URL=http://127.0.0.1:18781/lab/return/ node tools/validation/verify_persistent_rails.cjs`.
Native comparison: `python -m ping_pong_sim.experiments.persistent_rail_audit --output results/iterative-rails-20261212/native.json --seed 20261213 --cases 140 124 --repeats 2 --policies slices iterative`.

Native rendering needs a working display. Use `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1` for the comparison. Raw runs go under ignored `results/`; measured conclusions belong in a curated report. No performance improvement follows from the architecture alone.
