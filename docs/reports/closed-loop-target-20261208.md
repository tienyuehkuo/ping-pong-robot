# Specified-target closed-loop correction — 2026-12-08

## Scope and actual wiring

The prior adapter incorrectly substituted a fixed outgoing velocity for the user's hit target. It now calls the existing `direct_contact.search_direct_contact` with the camera-estimated incoming state propagated to the scheduled interception time and the **original world-space position/time target**. The accepted controller-only contact and aerodynamic flight predictor optimize racket normal/point velocity directly. No world rollout, true ball state, fixed outgoing-velocity fallback or outcome-based target selection enters planning.

Target XYZ, elapsed time after the **scheduled** hit and tolerance are editable and exported. Target coordinates need not be on the table. Demo domain validation permits +/-5 m coordinates, 0.05..0.65 s duration and positive tolerance up to 1 m. Omitted query fields intentionally default; malformed numeric strings, NaN and infinity are rejected, not silently clamped. Target is part of concurrent-generation deduplication identity.

Full actual detector/estimator/target search/fine verification/path-generation wall time is charged on the serialized virtual worker. Production search has an 80 ms cooperative budget, 120 evaluations and one fine verification. Best-effort/no-candidate and late/no-command cases remain visible. Existing numerical search bounds do not establish actuator feasibility.

The newest effective command before max(310 ms, hit deadline - 40 ms) drives the actual finite racket. The same native table/net/cameras, launch, material/aerodynamic parameters and contact pair remain unchanged. Incoming integration remains 100 us until commit; after commit it uses the existing accepted contact TIMESTEP (15.625 us), including no-command worlds, to resolve the added stiff collision. Only launch initializes the ball; outgoing velocity is never assigned from the plan.

## Markers and scoring

- Magenta sphere/cross: original specified hit target, visible from the start.
- Cyan sphere: estimated interception point, only after an eligible plan becomes effective, frozen with the stroke.
- Green: controller-predicted outgoing path. Yellow: independently recorded actual path, diagnostic only.
- Markers are added only to the overview, not sensor RGB. Known far targets adjust overview framing, never using a future actual outcome.
- Physical position error is scored at **scheduled hit deadline + requested duration**, interpolated from recorded samples. It is not shifted to actual contact or the closest pass. The interface explicitly says “After scheduled hit.”
- Predictor target status/error and physical target error/success are separate. A contact, negative outgoing X velocity or solver target_met is not counted as physical target success.

## Earlier verification (superseded by final results below)

- Installed wheel outside source, native OSMesa, Docker-selected tests: **89 passed in 152.87 s**. These include real RGB-to-fit-to-target-plan-to-native-contact-to-outgoing-RGB, target validation/round-trip, no-candidate adapter, changing target changes racket action, causal markers, absent/late commands, HTTP disconnect and generation lifecycle regressions.
- Functional build tests deliberately inject 2/5 ms modeled detector/solve costs and a generous 1 s / 300-evaluation search budget, so hardware speed is not an accuracy oracle. Production still charges real measured wall time.
- The initial reviewed wheel differed only in a timing-label clarification. Its earlier checks above are historical; final resolved-contact package results are recorded below.
- Chromium acceptance passed editable target round-trip, accepted solver identity, magenta pixels in native canvas, causal interception marker, actual physical contact, outgoing RGB estimate, requested/actual paths, causal delivery/compute availability, animation/pause/scrub/replay/speed/export, and a 500 ms command-delay no-contact case. No browser errors. Screenshot inspected; marker is visible in the overview.
- Read-only independent review confirmed target forwarding, no fixed-velocity fallback or world-state feedback. Its valid timing-label concern was corrected; fixed scheduled-time scoring is intentional.

## Historical diagnostic failure before contact coupling correction

Target **(-0.8, 0.2, 0.35) m at virtual 850 ms**, tolerance 50 mm. Production measured-time run committed update 1:5 and made one physical contact at **449.6 ms**. The direct solver reported target_met with predicted position error **0.089 mm**. The actual ball was at **(-1.18580, 0.21458, 0.30231) m** at the fixed target time: **389.0 mm error**, so **physical_target_met=false**. No table/net/floor contact was recorded in this execution.

Requested outgoing velocity was [-4.97487, 0.63647, 2.72421] m/s; actual post-separation velocity was [-6.26088, 0.69175, 2.41735] m/s (1.3233 m/s difference). Outgoing cameras each produced 17 accepted detections and the RGB-derived fit observed reversed flight. Its weak-spin status remains explicit. This intermediate result was NOT accepted as successful targeting. The adapter had bypassed the existing frozen calibrated contact model and integrated its added stiff contact at the coarse camera-scene timestep. The correction now reuses the unchanged calibrated-contact.json asset and resolves post-commit contact at the existing contact TIMESTEP, with no new fitting, material/geometry retuning, per-shot world feedback or outgoing-state substitution.

Curated machine-readable evidence: `closed-loop-target-20261208.json`. Host load changes measured costs and chosen commands. There is no broad target success-rate claim.

## Container status

The user previously confirmed a Mac Docker image build and server startup. This target revision has **not** been rebuilt/run on that Mac or in Docker on the development host (no Docker runtime). Installed-wheel/native/browser verification is not container execution proof. The Dockerfile retains tests, now including target adapter tests. The standalone packaging has since been removed. Current launch: `docker compose -f docker/compose/compose.lab.yaml up --build`, then http://localhost:8776/lab/return/.

## Contact-resolution regression

A labeled synthetic controller fixture (not the deployed camera pipeline) uses the same target and fixed action at the accepted 15.625 us step and its 7.8125 us half-step. Both independently stepped executions make one contact. Target errors were **2.18 mm** and **3.56 mm** respectively; final positions differ by about 4.25 mm and outgoing velocities by about 0.014 m/s. The regression requires each target error <50 mm, position difference <10 mm and outgoing velocity difference <0.03 m/s. These are numerical/model integration checks, not hardware or broad-target accuracy claims.

## Final resolved-contact verification

The final installed wheel, tested outside the source checkout with native OSMesa, passed **90 tests in 202.09 s**. Production measured-time Chromium acceptance passed physical-target tolerance, original-target solver wiring, both markers, outgoing RGB, causal playback/export, edited-target round-trip and 500 ms command-delay failure; no browser errors. The final screenshot was inspected.

The original target (-0.8, 0.2, 0.35) m at fixed 850 ms was physically reached within **16.36 mm** (50 mm tolerance): actual position [-0.792658, 0.205469, 0.336442] m. One contact occurred at 450.906 ms; update 0:7 was committed. Predictor error was 0.00135 mm, separately reported, not used as actual accuracy. Outgoing cameras each accepted 17 detections; outgoing fit remains weak_spin. A subsequent table contact at 999.812 ms is retained in diagnostics, after the scored target epoch. No scoring-time shift, per-shot calibration or outgoing-state assignment was used.

The follow-up review raised a possible command-availability concern, but selection explicitly filters effective_s <= cutoff before activation at cutoff; a later-effective command cannot be selected. Absent/late-plan and late-command browser regressions pass.
