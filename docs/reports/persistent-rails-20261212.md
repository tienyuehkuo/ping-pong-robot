# Persistent progressive rails — negative deadline experiment

## Verdict

Separate, default-off `persistent_rails` is implemented, but **do not replace the slice baseline with it**. Eight alternating-order native runs (two cases × two repeats × two modes) produced **0/4 committed swings** for persistent rails versus **3/4 contacts** for existing slices. Neither mode met the 50 mm physical target tolerance. This small shared-host experiment is not a general hit-rate or speedup study.

## Architecture

Each numerical lane has one scheduler-submitted blocking mailbox worker. Within one immutable objective it stays inside a public SciPy solve, retaining optimizer internals. Validated callbacks publish without returning from the optimizer. Successor objectives use coalesced immutable snapshots; all camera frames and observations remain retained. Defaults and `rail_loops` remain separate.

```mermaid
flowchart LR
  C[Frames: lossless FIFO] --> D[Persistent RGB detector]
  D --> H[Capture-time-sorted observations]
  H --> E[Flight mailbox worker]
  E --> F[One live least_squares call per snapshot]
  F -->|validated improving callbacks| M[Latest accepted flight]
  F -->|next iteration, same optimizer state| F
  M --> R[Return-hit mailbox worker]
  R --> S[One live SLSQP call per flight snapshot]
  S -->|fine-replayed improvements| V[Revision and hold checks]
  S -->|next iteration, same optimizer state| S
  V --> K[Command and reaction delay, fixed commitment]
```

The scheduler still accepts publications, records history and feeds successor objectives; it no longer dispatches every numerical iteration. Validation/export/copying and Python contention still cost time. Dense 451-point flight curves and fine outgoing replay have not been eliminated.

SciPy internals are retained **only within one uninterrupted call on an unchanged objective**. Changed inputs start new public calls, not continuation of private SciPy state. Converged/budget-exhausted workers block instead of repeatedly restarting unchanged input. No custom optimizer is introduced.

Protected RGB detection is a prewarmed spawn process with worker-local affinity/library limits, not an exclusive CPU reservation. Supported numerical boundaries can wait for detection without ending the optimizer call. Established flight fits stop at public iteration callbacks when observations change; return searches stop via the existing evaluation-budget guard when a newer flight revision appears. New work is deadline-gated. Bootstrap/first post-bounce ownership fits are deliberately not preempted. Safe boundaries are cooperative: ongoing physics, validation and publication may finish after a cutoff.

Bounce/impact holds remain authoritative. Independently validated intermediate fits are usable without claiming convergence. Intentional stops take a provisional path, not a cold retry solely because SciPy reports nonconvergence. Observation-source freshness and downstream estimate-revision checks are distinct. Stale candidates remain auditable but cannot activate commands.

## Native observations

Seed **20261213**, cases **140 (strong topspin)** and **124**, default delays/target, `protect_detection=True` in both modes. Order alternates by case/repeat. Commitment cutoff **410 ms**, nominal contact **450 ms**. Times are publication availability, before 15 ms command/reaction delay.

| Repeat | Case | Mode | First usable flight ms | First hit solution ms | Eligible at commit | Physical result |
|---|---|---|---:|---:|---:|---|
| 0 | 140 | slices | 162.06 | 319.32 | 1 | contact, target error 161.26 mm |
| 0 | 140 | persistent | 148.31 | 467.04 | 0 | no committed swing |
| 0 | 124 | persistent | 161.33 | none | 0 | no committed swing |
| 0 | 124 | slices | 157.65 | 215.10 | 2 | contact, target error 151.99 mm |
| 1 | 140 | persistent | none | none | 0 | no committed swing |
| 1 | 140 | slices | 189.96 | none | 0 | no committed swing |
| 1 | 124 | slices | 158.53 | 275.81 | 2 | contact, target error 151.99 mm |
| 1 | 124 | persistent | 159.69 | 457.23 | 0 | no committed swing |

All **136/136 delivered frames** were processed (17/run), with **zero frame drops and zero solve errors**. Each persistent run recorded **four callback publications within one flight job**. Three runs started two numerical workers and processed 14–15 objectives; the other started only the flight worker (nine objectives), because no flight estimate was accepted in time. Independent real-optimizer call-count tests—not publication counts alone—establish that multiple improvements occur inside one live optimizer invocation.

Traces show superseded return-hit jobs and late/no accepted solutions, not four executed misses. In persistent case 140/repeat 0, earlier return jobs were invalidated by newer estimates; the first hit solution arrived at 467.04 ms, after commitment and nominal contact. Case 124/repeat 0 published none. Integration, validation/export, restart, GIL and detection-wait costs were not separately profiled. Removing iteration-level scheduler resubmission alone did not fix deadline behavior.

## Reproduction and evidence

Raw local artifact: `results/persistent-rails-20261212/native.json` (ignored, every exported run preserved). Curated conclusions and runnable tooling are tracked. World execution is independent scoring only; no MuJoCo truth enters control. Net, aerodynamics and frozen racket calibration are unchanged.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 DISPLAY=:107 MUJOCO_GL=glfw LIBGL_ALWAYS_SOFTWARE=1 .venv/bin/python -m ping_pong_sim.experiments.persistent_rail_audit --output results/persistent-rails-20261212/native.json --seed 20261213 --cases 140 124 --repeats 2
```

Use an available native display (this audit used temporary Xvfb). Startup is measured separately; IPC and controller wall time remain charged. Offline rendering takes much longer than the subsecond controller clock. Small focused tests briefly overlapped some offline generation: this is not an isolated-host benchmark.

Focused tests cover real optimizer call counts, process wake/failure, intentional-stop no-cold-retry behavior, FIFO retention, stale/hold rejection, mailbox reuse, config isolation and audit accounting. Integrated selected regressions: **118 passed, 4 skipped in 39.16 s**. Rendering-dependent regression checks were skipped after the old temporary display closed; no fresh native bounce-regression acceptance is claimed for this patch. The eight comparison runs rendered successfully. Browser acceptance subsequently passed on its own fresh display: config round-trip, all frames retained, two numerical workers reused across objectives, 11 callback timeline markers, native frame progression, animation/pause/scrub/replay/speed/export, and zero JavaScript errors. The scene/timeline screenshot was inspected. Local browser evidence is under `results/persistent-rails-20261212/browser/`. Python compilation, validator JavaScript syntax and `git diff --check` passed. No full-suite, installed-wheel, Docker build/run, hard-real-time or general accuracy claim is made.
