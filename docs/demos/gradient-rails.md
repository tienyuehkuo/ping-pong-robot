# Continuous prioritized gradient rails

This default-off experiment implements the clarified gradient-step design, not the earlier SciPy iteration/callback experiments. In Physical camera return, select **Continuous gradient rails**, then Generate. Existing experimental modes are mutually exclusive; defaults and main's numerical solvers remain unchanged.

## One iteration means one gradient-descent proposal

Each solver owns a persistent thread and retained candidate. At every boundary it reads the newest full upstream input, re-scores the retained candidate against that input, computes the gradient, and makes exactly one fixed-rate projected update:

	x_proposal = project(x_retained - learning_rate * gradient)

It evaluates the proposal against the current-input incumbent, retains the current best parameters, and publishes a validated best when improved or when new upstream data requires revalidation. It does not wait for the target tolerance or optimizer convergence. No line search, SciPy optimizer call, momentum, full-solve bootstrap, iteration-count cap, or scheduler resubmission per numerical step is used. Unchanged input still receives further gradient updates until the finite demo's command/reaction deadline. A rail waits only when it has no usable upstream input.

Flight starts from the existing deterministic linear ray seed, then uses the calibrated bearing objective, including the existing explicit 100 rad/s spin prior. Fixed coordinate scales are 0.05 m, 1 m/s and 500 rad/s; learning rate 0.0001. One proposal uses two forward-sensitivity evaluations (incumbent and candidate, also used for quality checks). Epoch transport uses the same flight dynamics. Physical segment changes reset incompatible state; all delivered frames and full history remain retained.

Return-hit uses the existing frozen calibrated contact law and specified world-space target at fixed outgoing duration. Its gradient combines the existing outgoing-flight adjoint with finite differences of the small contact map only—not finite differences of many full outgoing flights. Coordinates are normal azimuth/elevation and velocity normalized by 20 m/s; learning rate 0.00001. Velocity is projected to the existing search bound. Contact branch switches are nondifferentiable. Fine replay validates impact and coarse/fine consistency, not target attainment; valid best-effort candidates may publish. Candidate parameters survive failed revalidation; stale costs do not.

## Three continuous rails and priority

```mermaid
flowchart LR
  I[Image thread: highest priority] --> H[Full retained observation history]
  H --> F[Flight thread: read latest input]
  F --> G[Retain best and one gradient update]
  G -->|next iteration| F
  G --> E[Latest validated flight]
  E --> R[Return-hit thread: lowest priority]
  R --> S[Retain racket and one gradient update]
  S -->|next iteration| R
  S --> C[Best completed return and command gate]
```

	delivered images → retained observations → flight estimate → return-hit result
	image thread            flight thread          return-hit thread
	highest priority        middle priority        lowest priority

On Linux, each worker applies and reads back its native-thread nice level. With normal starting nice 0, the observed levels must be image **0**, flight **5**, return **10**. The scheduler/main thread is not reniced; threads exit rather than attempting privileged priority restoration. Setup failure is explicit—there is no silent equal-priority fallback. Docker's Linux environment is the portable route for non-Linux hosts; container execution is not implied by native verification.

These are **OS weighted scheduling priorities**, not strict real-time preemption. Python's GIL can still cause priority inversion, and native library threads/other host work can contend. Numerical threads yield the GIL between iterations. Use startup library caps:

	OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

No host scheduler, sysctl, global thread-pool limit, or real-time privilege is changed. Priority setup, native thread IDs, observed nice levels and library startup environment are exported in scheduler_execution.priority.

## Safety and measurement

Inputs are immutable during one numerical iteration. A normal same-segment flight update does not erase the best completed return result or discard an in-flight iteration. Its source revision stays explicit; the next return iteration adopts the new fit and re-scores its retained candidate. Actual safety holds and physical segment changes revoke incompatible executable results. The return solver consumes the latest accepted flight estimate, not raw observations awaiting estimation. World truth is independent scoring only; physics, net, frozen calibration and deadlines are unchanged.

Every numerical job exports source/read revisions, worker identity, gradient-update count, optimizer-call count, objective before/after, retained-candidate status and measured phase costs. A gradient update still needs propagation/evaluation and safety checks. Gradient, validation, segmentation/handling and output-generation costs remain charged, not hidden behind the phrase “one step.” Plot tooltips show per-step costs; the live plot shows observed priorities. Accepted dots, rejected crosses, safety holds and return→command handoffs remain distinct.

## Reproduce

From an installed checkout on Linux with a working native display:

	python -m pytest -q tests/test_gradient_pipeline.py tests/test_gradient_flight.py tests/test_gradient_return.py
	python -m ping_pong_sim.experiments.gradient_rail_audit --output results/gradient-rails-20261213/native.json --seed 20261213 --cases 140 124 --repeats 2
	DEMO_URL=http://127.0.0.1:8776/lab/return/ node tools/validation/verify_gradient_rails.cjs

The audit compares the default finish-then-update baseline with gradient rails in alternating sequential order. Raw runs belong under ignored results/. Scheduling/gradient correctness does not establish a hit-rate or speed improvement; measured outcomes must be reported separately.
