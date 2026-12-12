# Remove bootstrap capture-span deadlock — 2026-12-12

## Scope

Removed the table-hit detector’s 130 ms maximum bootstrap capture span and its constructor setting. Initialization still searches the earliest identifiable prefix, requires four valid observations per camera and 35 ms of temporal span, and retains existing fit-quality and possible-impact checks. Pre/post-impact quarantine, frozen fits, confirmation logic, physics, calibration, planner search and deadlines are unchanged. This is not a full bounce-aware estimator or an uncertainty-model redesign.

Bootstrap audit now exports a reason, per-camera counts, capture span and remaining minimum requirements. Rejected-fit messages are retained in the audit instead of silently discarded. All recorded observations remain stored.

## Exact supplied failure

User export `93434567df8d45f19e561985ab8b0130`, seed `20261213`, case `22`, clean, concurrent FIFO, 450 ms hit deadline. The supplied run processed 17/17 images with no drops but returned `table_hit_waiting` for all 14 nonempty estimation results and contained no return-hit stage. The first four-per-camera prefix spans 159.2199 ms, exceeding the old 130 ms limit.

A compact bearing-only fixture is retained at `tests/fixtures/bootstrap-case22.json`. It contains original RGB bearing measurements and fixed production camera poses/clock offsets, not launch/world trajectory information. Replaying these observations initializes when the capture at 166.4059 ms is included, then refines through all 17 observations (camera counts 8 and 9).

## Verification

- Red/green regression: clean sparse flights requiring 157 ms and 247 ms to collect four observations per camera both failed on the original code and pass with the cutoff removed.
- Final focused suite: **54 passed, 5 skipped in 2.22 s** across table-hit, virtual-time scheduler, timing demo, closed-loop demo, Lab and multiview bearing tests. Includes recorded-case replay, explicit fit-rejection diagnostics, impact-overlap rejection, frozen prefit protection, postfit confirmation, and no-false-bounce checks. Opt-in native tests were skipped in this invocation.
- Separately ran native `make_batch(seed=20261213, case=22, mode="clean", config=TimingConfig(), physical=True)` with real rendering, measured concurrent callbacks, unmodified planner/physics and a counting wrapper delegating to the original `plan_return`. **4 actual return-planner calls; 17/17 detections; zero queue/stale drops; final prefit retains all 17 observations; no solve exceptions.**
- This native run recorded one physical racket contact at 448.594 ms, a committed plan, and **10.900 mm actual target error**, within the 50 mm tolerance. It produced five initial `table_hit_waiting` results and four later `weak_spin` results. Counts and physical outcomes are measured examples, not cross-host timing guarantees.
- Raw fixed native export and diagnostics are in ignored `results/bootstrap-fix-20261212/case22*.json`.
- `git diff --check` passed. No new browser/UI, wheel, Docker or full-suite acceptance is claimed for this change. The native Xvfb process was trap-cleaned after the reproduction.
