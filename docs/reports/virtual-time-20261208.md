# Virtual-time timing audit — 2026-12-08

Frozen seed 20261207, clean RGB, cases 0 (standard incoming) and 6 (diagonal),
450 ms deadline. Eight runs, no successful-case resampling. Installed wheel
executed outside the checkout; algorithm wall durations charged 1:1.
Measured durations vary with host load; these are observations, not universal bounds.

| Case | Scenario | Compensated error (mm) | Ignored error (mm) | Queue drops | Expired updates |
|---|---|---:|---:|---:|---:|
| 0 | default | 2.8 | 379.3 | 0 | 0 |
| 0 | loaded_latest | 12.3 | 697.0 | 9 | 2 |
| 0 | loaded_fifo | 36.3 | 1280.6 | 0 | 11 |
| 0 | expired | no plan | no plan | 0 | 14 |
| 6 | default | 3.6 | 361.7 | 1 | 0 |
| 6 | loaded_latest | 20.0 | 851.9 | 8 | 1 |
| 6 | loaded_fifo | 21.6 | 1540.5 | 0 | 9 |
| 6 | expired | no plan | no plan | 1 | 11 |

Defaults: delivery 20 ms, uniform jitter ±5 ms, command 5 ms, fixed reaction
10 ms. Loaded cases add 80 ms per eligible solve; FIFO retains backlog while
latest retains newest pending image per camera. Expired cases use 500 ms command
delay: both correctly produce no active plan by the deadline. Post-deadline
computation is retained in metrics, not used to rescue the hit.

Both comparison policies share fitted states, consumed captures and command
activation times. Only timestamp compensation differs. Actual flight is used
only for scoring/display. These are ideal contact-POINT errors, not executed
racket collisions or return-flight success. Six cases had active plans; both
expired cases are retained with null errors. No solver exceptions were reported.

## Verification

- Installed-wheel six-file regression suite: **61 passed in 87.01 s**, native
  OSMesa rendering enabled, running from `/tmp` without source imports.
- Chromium: simultaneous native views, delivered-image causality, animation,
  pause/scrub/replay/speed, JSON export, charged wall computation, latest drops,
  FIFO backlog, expired commands and no-ball/no-plan all passed.
- Independent read-only causality review found no clear future-data leakage.
- Existing estimator, detector, calibration adapter and table scene unchanged.
- Docker unavailable on development host: actual container build/run unverified.

Reproduce after installing the package and OSMesa:

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 \
python -m ping_pong_sim.experiments.virtual_time_audit --output reports/virtual-time-audit
```

Full compact summary: [JSON](virtual-time-20261208.json). Raw frames and full
traces are generated locally under ignored `reports/`, not committed. See
[demo instructions](../../README.timing.md) for all timing assumptions and limits.
