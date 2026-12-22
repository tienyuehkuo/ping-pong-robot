# Six-axis arms attached to the rally rackets

The rally viewer at /lab/rally/ now renders two mirrored instances of selected
concept **05, six-axis anthropomorphic arm** following the persistent rackets.
Launch the regular Lab with `.venv/bin/python -m ping_pong_sim.demos.lab_app` or
use the existing root Docker Compose application. Docker build/run has not been
verified for this change.

## What is connected

Each arm uses the gallery dimensions: 0.57 m upper arm, 0.57 m forearm and a
0.10 m rigid wrist-to-racket-centre offset along local tool Z. Bases are at
(+2.22, 0, 0.12) and (-2.22, 0, 0.12) metres in table coordinates. The second
installation is a proper 180-degree Z rotation, preserving handedness. Joint
convention: base yaw, shoulder elevation, relative elbow elevation, then a ZYX
spherical wrist. Full recorded racket orientation, including roll, is matched.

Analytic IK considers both elbow branches and both base/radial configurations,
unwraps equivalent angles around the previous solution, and selects the nearest
joint configuration. The wrist considers equivalent Euler branches and retains
previous yaw at exact gimbal lock. Fixed link lengths and full-pose reconstruction
are tested. This is sampled continuation, not a guaranteed globally smooth joint
trajectory: singularities or failed reachability can still demand abrupt or
extreme joint motion. No C2 joint-space trajectory or between-frame speed guarantee
is asserted. The existing racket path remains C2.

The arms are **offline kinematic playback geometry** added only after both
camera controllers have finished. They are not native actuated bodies, do not
appear in controller camera images, and cannot affect the ball or world contacts.
The persistent physical racket remains the actual ball-contact surface. This
preserves the current controller/world boundary while exposing whether its
requested tool motion can be represented by the selected arm. Camera occlusion
by a real arm is not modeled in this stage.

## Diagnostics and honest failures

Per-frame arm state under samples[].arms includes six angles, FK attachment
position/orientation residuals, reachability, singularity margins and flags.
The page updates warnings with playback/scrub and exports the complete report
under arm_kinematics. Blue/teal links have no flagged checks; red/orange links
have warnings. A magenta connector shows the real gap when the requested racket
pose is beyond reach: the arm endpoint is projected to maximum reach, its links
are never stretched, and the racket/ball trajectories are never altered to fit.

Illustrative diagnostic thresholds (not hardware specifications):

- Joint ranges in degrees: base [-180,180], shoulder/elbow [-170,170],
  wrist yaw/roll [-360,360], wrist pitch [-120,120]. Unwrapped angles outside
  those ranges are flagged, not clipped or silently wrapped to evade travel limits.
- Joint speeds in rad/s: [8,8,10,15,15,20].
- Joint accelerations in rad/s²: [80,80,100,150,150,200].
- Near-singularity warnings: base radial distance below 0.02 m, absolute elbow
  sine below 0.05, or absolute wrist-pitch cosine below 0.05.

Rates/accelerations are finite differences of recorded samples, including
one-sided endpoint estimates. They do not bound peaks between frames. Warnings
do not reject hit solutions, alter deadlines or trigger opponent cycles.
Arm/table/net/self collision checks and avoidance are **not evaluated**. This
integration makes no collision-free, torque, actuator or hardware feasibility claim.

## Reuse a preserved recording

Use the domain-specific replay command without rerunning the camera/return solver:

```sh
MUJOCO_GL=osmesa python -m ping_pong_sim.experiments.arms.replay_rally_arms \
  reports/early-preparation/recorded.json --output reports/rally-arm/replay \
  --host 0.0.0.0 --port 18808
```

Provide the graphics library environment required by your host. Output includes
recorded.json, every native PNG in frames/, a contact sheet and rally-arms.gif.
The GIF preserves all native frames and centisecond-rounded recorded timing.
The command can serve the existing Lab UI using the saved run; its Run button
replays that same source, rather than launching a new physical rally. The source
run ID and file hash are exported under arm_replay. The normal Lab command still
generates a new camera-driven rally before attaching arms for playback.

Browser verification uses tools/validation/browser/verify_rally_recorded_playback.cjs for
full native playthrough and verify_rally_arm_playback.cjs for synchronized arm
warnings. Set DEMO_URL, PLAYWRIGHT_MODULE and optionally RALLY_RUN_ID as needed.

## Next stages

Joint-limited trajectory generation, collision checks, arm-aware hit selection,
real-arm camera occlusion and actuator dynamics remain separate work. Existing
sustained-rally, early-contact and 50 mm return-accuracy issues are unchanged by
an offline visualization.

## Verification (2026-12-19)

- Expanded focused suite: **100 passed, 4 skipped**, including IK roundtrips,
  mirrored rigid geometry, nearest branches across angle wrap, exact wrist
  singularities, unreachable targets, rate flags and existing autonomous-rally
  regressions. Native arm-only suite with TEST_NATIVE_RENDER=1: **10 passed**.
- Playback-clock/stall regression passed. Installed wheel passed five exact
  module/asset comparisons and out-of-checkout IK, page and replay imports.
- Preserved source run feb57588ab104050bc5394f7c47754d1 was replayed once with arms;
  all 361 native ball/racket samples, events, controller evidence, execution and
  outcomes were compared unchanged. The source file hash is retained in arm_replay.
  This is not a fresh camera/controller run or improved rally-performance result.
- Both arms matched all sampled full poses: maximum attachment error below
  7.3e-16 m, orientation residual below 1.7e-15 rad. No unreachable or near-singular
  samples occurred in this recording. The largest sampled joint increments were
  0.153/0.136 rad; no configuration flip was observed.
- The +X arm had **54 joint-range-warning samples and 15 acceleration-warning
  samples**; the -X arm had **9 acceleration-warning samples**. No speed-threshold
  violations occurred. Per-axis sampled peak accelerations reached **211.6 rad/s²**.
  These are illustrative-limit violations, not a claim about a particular motor.
- Native browser full-playthrough acceptance: **337 distinct displayed frames of
  361**, both physical contact/outcome neighborhoods, controls, exact six-second
  endpoint and no page errors. The arm-specific browser check independently
  confirmed per-frame diagnostic flags after scrub, replay and pause.
- All 361 native PNGs, a 361-frame 480 x 300 GIF (12,526,056 bytes), contact sheet,
  source-independence audit and browser screenshots are under ignored
  reports/rally-arm/. Native staging/contact/recovery views were visually inspected.

The unchanged source recording has two legal receives, one opponent-table return
and 57.5 mm landing error; the second contact was early and its return hit the net.
The arm visualization does not improve those results. Full repository regression,
fresh full camera-driven native generation and Docker build/run were not rerun
for this arm-only integration. Viewer reachability is separate from worker-browser
verification.
