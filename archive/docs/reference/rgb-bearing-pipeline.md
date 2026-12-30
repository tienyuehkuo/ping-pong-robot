# RGB to asynchronous bearing streams

This first perception milestone leaves the accepted aerodynamic solver unchanged.
It consumes actual RGB images, not simulator-projected centers or depth. It is a
small orange-ball baseline, **not a general recognizer or a working rally controller**.

## Boundary

1. Capture uint8 RGB H×W×3 with the acquisition timestamp, not arrival/completion time.
2. `observe_ball` thresholds orange pixels and finds connected components. Tiny,
   elongated, sparse and frame-edge components are rejected. One accepted blob
   returns a pixel centroid; none returns missing; multiple returns ambiguous.
   A yellow robot arm passes the same loose color test, so at least a third of a
   blob must also be clearly orange. Where a ball overlaps the arm in the picture,
   only its orange part is measured, which can move the center by a pixel or more.
3. `CameraCalibration.pixel_ray` subtracts principal point, divides by focal
   lengths, numerically inverts Brown–Conrady distortion, and normalizes [x,y,1].
4. `frame_to_bearing` produces theta from local -Z and phi from +X toward +Y,
   exactly matching `multiview_bearing`. `solver_stream` omits abstentions and
   enforces strictly increasing acquisition times; no frame matching/interpolation.
5. Supply each stream and calibrated Observer to the existing estimate function.
   Wait for at least two detections per camera; that count alone does not prove
   observability or reliability. Retain and inspect solver status.

Optical camera axes are +X right, +Y down, +Z forward. Observer.rotation_to_world
maps these axes into the table/world frame (+Z up). MuJoCo cameras instead use
+Y up, -Z forward; the audit explicitly converts with diag(1,-1,-1).
Pixel centers are zero-based; an ideal centered image uses ((W-1)/2,(H-1)/2).
Focal lengths are in pixels, angles radians, positions meters, time seconds.

Calibration is supplied, not estimated. Distortion order is k1,k2,p1,p2,k3,
with zero skew. Supply intrinsics for the **actual output resolution/crop**;
mismatched dimensions are rejected. A successful inverse numerical solve does
not establish that a pathological distortion map is one-to-one: calibrations
must be validated over their image domain. No fisheye/rolling-shutter model.
Known clock offset means world_time = capture_time + clock_offset_s. It is
applied exactly once, by the solver. This detector currently requires nonnegative
camera timestamps; choose a shared positive reference for relative-clock inputs.

### Telling the ball from a yellow arm

The dividing hue (`ORANGE_MAX_GREEN`) is a calibration for this ball and arm under
white light, not a general rule. A real robot needs it checked for its own camera,
ball, arm paint and lighting.

It was chosen on two four-second rallies and then checked on four others, with the
arms drawn into recorded camera pictures afterwards. Of 1,449 pictures in those four
where at least 95% of the ball was visible, 98% gave its position within 3 pixels and
none a wrong one. The previous rule managed 37%. Without arms the new rule finds
99.3%, against 99.6% before. It also held up with green shifted by 10% either way,
30% less light and mild pixel noise. A ball hidden by an arm is still not seen, and
the center of a partly hidden one is often 2 to 4 pixels off.

## Python use

```python
from ping_pong_sim.perception.camera_bearing import frame_to_bearing, solver_stream
from ping_pong_sim.estimation.multiview_bearing import estimate

# calibration: CameraCalibration with known optical-to-world Observer
observations = [frame_to_bearing(rgb, capture_time, calibration)
                for rgb, capture_time in captures]
stream = solver_stream(observations)
# Build each camera's stream separately, preserving asynchronous acquisition.
fit = estimate(streams, observers, angular_sigma_rad=.0015,
               spin_sigma_rad_s=100.)
```

The angular sigma here is an explicit benchmark setting, NOT a detector confidence
estimate. Pixel errors are anisotropic and depend on focal length/distortion;
the accepted solver currently supports scalar/per-camera isotropic angular noise,
not per-detection covariance or an outlier mixture. Area radius is diagnostic,
never a depth measurement. No temporal association/tracking is implemented yet.

## Reproduce the native audit

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 python -m ping_pong_sim.experiments.bearing.rgb_bearing_audit   --cases 12 --seed 20261207 --output reports/rgb-bearing-20261207
TEST_NATIVE_RENDER=1 MUJOCO_GL=osmesa python -m pytest -q   tests/integration/simulation/test_ball_observation.py tests/integration/experiments/test_camera_bearing.py tests/unit/estimation/test_multiview_bearing.py
```

Install the project and its test extras first. OSMesa's shared library must be
installed on the host. The existing Docker demo is not yet an RGB viewer; this
milestone adds a command-line audit and image previews, not changed browser UI.

Each launch is independently stepped in MuJoCo using the established external
wrench law. Captured images replay those world positions through native cameras;
they are not predicted trajectories. Calibration accesses static camera geometry.
Only RGB, capture time and static calibration enter perception. World positions
are used after detector output for scoring and future-state comparison only.

The audit uses two 640×480 cameras, 1.2 m baseline, 30 Hz each, 7 ms phase offset,
±0.5 ms timestamp jitter, 10% scheduled drops and a known 23 ms clock offset on
camera 1. Fit uses captures up to 300 ms; forecast is scored at 450 ms (150 ms
beyond scheduled observation end, potentially longer beyond last retained frame).
Both clocks have a common +1 second origin. Cases and random degradations have
fixed seeds. All modes share the same native base images per launch.

Modes: clean, RGB noise sigma 8/255, Gaussian image blur radius 2 pixels (not
physical exposure/motion blur), a fixed central image occluder, a second compact
orange distractor, black frames, and a distractor with no ball. Degradations are
image-space stress tests, not physically validated camera models. Compact orange
clutter **alone can be accepted as the ball**: missing/ambiguous rejection is not
a false-positive guarantee. White balls, lighting changes, severe blur, tiny balls,
real backgrounds and genuine motion blur remain unvalidated.

Outputs: summary.json (all fit statuses and timings), measurements.json (every
frame including rejected observations and exported theta/phi/time), calibration.json,
and annotated per-camera PNG previews. Detection/adapter timing excludes rendering,
acquisition, degradation, solver and planning; fit timing excludes future prediction.
Forecast error summaries include returned nonconverged fits. Optimizer convergence
(including weak-spin/ill-conditioned outcomes), strictly ok statuses, and within-10-cm
counts are separately reported; convergence is not reliability. No-ball frames have
explicit false-positive counts and no pixel/forecast error against an invisible
target. Hallucinated fits on absent-ball input are still counted as returned fits.
Report every failure, not just successes.

Next: temporal association and clutter rejection, confidence/outlier handling,
then real recorded footage and measured camera calibration/clock/exposure errors.
