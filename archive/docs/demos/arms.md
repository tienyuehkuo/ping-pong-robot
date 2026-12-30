# Ten ping-pong arm designs and movement animations

Open **http://localhost:8776/lab/arms/** after starting the canonical application:

    docker compose up --build

Or use the existing local Lab CLI with native rendering available:

    python -m ping_pong_sim.demos.lab_app --host 127.0.0.1 --port 8776

The gallery displays **ten different articulated mechanisms**, not ten color
variants of one arm. Every tile animates native MuJoCo-rendered geometry. Select
one for a larger view; all ten stay on the same clock. Play/pause, replay, scrub,
playback speed, and oblique/side/top camera regeneration are available. The
recorded-run export includes individual samples, joint/drive values, mechanism
metadata, kinematic closure residuals and scope/provenance.

## Scope: movement concepts, not validated robot hardware

These are dimensioned **kinematic concept designs** for a regulation table and
ping-pong racket. Geometry is placed from analytic mechanism kinematics and
rendered natively; it is not integrated through motors, masses or joint torques.
The six-second animation is an illustrative preparation/strike/follow-through/
recovery cycle, not an asserted real-time 4 m/s hardware performance test.
A strike phase shows a racket sweep, not a verified ball contact.

No ball is played and no camera-return controller is running in this gallery.
The existing camera-only rally remains unchanged. Scripted demo timing does not
start or hand off an autonomous receive cycle. The table/net viewing context is
unchanged; supports, links, joints and tools are decorative kinematic geometry.
No collision filtering, tension optimization, fatigue/structural model, torque
limits, power supply, joint-rate feasibility or safety certification is implied.
Do not build or power these mechanisms from these animations alone.

## Shared demonstration task

Frame: metres, seconds, radians; +X toward the receiving end, +Z up, table Z=0.
The table end is X=1.37 m. Both visual comparison and trajectories use identical
frame, camera and timing. The red 120-mm-radius disk is the existing illustrative
racket geometry, not a selected physical paddle. Yellow shows its centre path.

The reference racket-centre waypoints are:

| Time s | X m | Y m | Z m | Phase leading to next waypoint |
|---:|---:|---:|---:|---|
| 0.0 | 1.85 | 0.00 | 0.42 | prepare |
| 1.6 | 1.90 | −0.33 | 0.39 | strike |
| 2.2 | 1.43 | −0.08 | 0.29 | follow-through |
| 2.8 | 1.32 | 0.20 | 0.34 | recover |
| 4.1 | 1.80 | 0.36 | 0.53 | recover |
| 6.0 | 1.85 | 0.00 | 0.42 | cycle endpoint |

Quintic interpolation stops at the waypoints and smoothly returns to the initial
pose. Face normal varies with yaw and pitch. This simple path was chosen to
show coordination, reach and mechanism motion, not to meet the demands of a
particular measured ball flight. Playback speed only changes how it is viewed.
Joint angles may wrap by 2π; exported pose values are not an unwrapped executable
trajectory or a feed-forward motor command. The common tool mount is 0.10 m
behind the racket centre along its normal, except the rigid hexapod bracket.

## The ten designs

### 01. Cartesian striking gantry — PPP + RR, five driven axes

A lateral bridge carries fore/aft and vertical slides; a two-axis wrist sets
racket orientation. End frame posts: X=2.25 m, Y=±0.95 m, rail height Z=1.0 m.
The demo moves all three stages and both wrist axes.

**Ping-pong role:** predictable full-width placement and independently controlled
strike height. **Main cost:** carried axis mass, beam compliance, stop distance
and a large structure. It is the first transparent numerical baseline, not a
selected physical build.

### 02. Cylindrical sweep arm — RPP + RR, five driven axes

A yawing column with a vertical carriage and radial telescope places the wrist.
The column is at X=2.20 m, Y=0; the static mast rises to Z=0.95 m. The boom has
overlapping outer and inner sections, shown separately.

**Ping-pong role:** cover both wings from one compact pedestal. **Risk:** radial
reach and yaw demand are coupled, with boom bending and cable-management limits.
This is a vertical-height/radial architecture, distinct from the elevating boom
in design 03.

### 03. Spherical telescopic striker — RRP + RR, five driven axes

Azimuth and elevation joints at (2.22,0,0.05) aim a telescopic boom. The same
racket path is reached by changing boom pitch and extension, rather than sliding
on a vertical mast. Its outer visible sleeve is 0.33 m long.

**Ping-pong role:** long reach with little folded-elbow sweep. **Risk:** telescope
stiffness and extension inertia; wrist angles must compensate boom orientation.

### 04. SCARA with descending wrist — planar 2R + PZ + RR, five axes

Two 0.55 m horizontal links rotate at Z=0.85 m from base (2.20,−0.15,0.85).
A quill descends from their common endpoint, followed by an orienting wrist.

**Ping-pong role:** fast lateral/table-depth movement without lifting long links.
**Risk:** elbow singularities, overhead sweep volume and a compliant extended
quill. The animation preserves both horizontal link lengths.

### 05. Six-axis anthropomorphic arm — six revolute axes

A yaw/shoulder/elbow chain positions a spherical 3R wrist. Upper and forearm
lengths are each 0.57 m; shoulder position is (2.22,0,0.12). Analytic two-link
positioning and relative wrist Euler rotations generate the demonstrated pose.

**Ping-pong role:** flexible forehand/backhand tool attitude and a familiar
industrial-arm architecture. **Risk:** joint-coupled speed/torque, distal mass,
configuration singularities and self-collision. No vendor inertias are assumed.

### 06. Redundant seven-axis arm — 3R shoulder + elbow + 3R wrist

Uses the same shoulder and 0.57 m link lengths as design 05. An elbow-swivel
motion moves the elbow around the shoulder-to-wrist line while preserving tool
pose. The changing elbow posture is visible in the animation.

**Ping-pong role:** alternate elbow routing around table and cameras, and possible
singularity avoidance. **Risk:** more joints, inertia and redundancy planning;
seven joints do not automatically mean higher racket speed.

### 07. Five-bar parallel sweep arm — 2R parallel XY + PZ + RR, five axes

Two base cranks at (2.17,±0.72,0.80) close through passive elbows at the same
carriage. Proximal links are 0.58 m, distal links 0.73 m. The common carriage
carries a vertical quill and wrist. Four fixed-length constraints are checked.

**Ping-pong role:** stationary positioning motors and light planar output.
**Risk:** parallel-chain singularities, restricted workspace and amplified joint
forces. Passive elbow pivots are distinct from driven base cranks.

### 08. Delta parallel striker — 3R parallel XYZ + RR, five axes

Three driven 0.36 m upper arms pivot around a 0.52 m-radius base at
(1.90,0,1.28). Paired 1.05 m lower rods guide a 0.12 m-radius platform; pairs
represent the parallelogram geometry that preserves platform orientation.
An orienting wrist handles the racket. Nine fixed-length constraints are checked.

**Ping-pong role:** low translating mass for 3D preparation. **Risk:** a large
frame, parallel singularities, wrist clearance and limited platform rotation.
The first shorter rod choice was rejected because it could not reach the full
common path; the shown dimensions have valid closure at all sampled times.

### 09. Four-cable court carriage — seven drives, five independent DOF

Four winches vary the cable lengths to an overhead XY carriage. A vertical quill
and two wrist axes complete the mechanism. Frame corners use X=1.05/2.35 m,
Y=±0.90 m, Z=1.05 m. Each rendered cable length equals its exported drive length.

**Ping-pong role:** broad lateral coverage with stationary winches and a light
carriage. **Risk:** positive tension, sag, compliance, vibration and controller
redundancy. Drawing taut cables proves geometry only; dynamic tension feasibility
has not been solved. Four cable drives control two planar DOF; do not count this
as seven independent task-space DOF.

### 10. Six-strut hexapod striking platform — 6-UPS, six driven lengths

Six prismatic struts connect paired base/platform anchors through passive
universal/spherical joints. Base centre: (2.12,0,−0.57), radius 0.58 m; platform
radius 0.18 m. A rigid racket bracket has local offset (−0.22,0,0.10) m. There is
no additional driven wrist. The animation shows both strut extension and platform
tilt with the same racket path as the other designs.

**Ping-pong role:** distributed loads and compact six-axis local pose control.
**Risk:** limited large sweeps, strut strokes/speeds, passive-joint angular ranges
and difficult singularity behavior. Only inverse geometric lengths are shown;
no force or actuator model is inferred.

## What is verified and what comes next

The numerical checks cover all ten IDs and distinct topologies, declared drive
counts, finite continuous sampled tool motion, exact cycle endpoint, changing
joint values, relative two-axis wrist normals, fixed-link closure, and cable
length consistency. Native/browser checks separately require ten distinct native
clips, visible frame progression, pause/scrub/replay, selection, exact final frame,
and all three camera views. Results must be reported from actual runs.

The designs are candidates, not ranked validated hardware. Next compare their
reachable task envelopes, joint/drive rates and accelerations, singularity
clearance, collision-free recovery, motor torque, cable tensions where relevant,
and structural/moving mass. Keep the ball/world/contact profile fixed when
integrating a selected arm into the existing camera-return loop.

Run mechanism and routing tests:

    python -m pytest -q tests/integration/demos/test_arm_concepts.py tests/integration/demos/test_lab_app.py

Run the native browser verifier (requires Playwright and native rendering):

    DEMO_URL=http://127.0.0.1:8776 node tools/validation/browser/verify_arm_gallery.cjs

TEST_NATIVE_RENDER=1 opts into the full native numerical gallery test. Local
development uses per-process OSMesa libraries under ignored reports when needed;
that is not Docker execution proof. All runnable app code remains under the
canonical package paths; no alternate server or duplicate Docker recipe exists.

## Export a recorded native overview animation

Use the run ID shown in the recording provenance or GET /api/runs. This command
only tiles existing recorded PNG frames; it never generates substitute geometry.

    python -m ping_pong_sim.experiments.arms.export_arm_gallery \
      --base-url http://127.0.0.1:8776 --run-id YOUR_RUN_ID \
      --output reports/arm-gallery/ten-arms.gif

The labeled GIF is a five-by-two simultaneous movement overview. Interactive
selection and higher-resolution individual views remain available in the app.
Generated images, GIFs and raw frame collections stay under ignored reports/.

## Verified evidence (2026-12-18)

- Selected combined regression suite: **50 passed, 3 skipped**; native opt-in skips are separate from the browser evidence below. Full repository suite was not rerun for this gallery.
- Final native browser acceptance passed oblique (120 degrees), side and top: ten distinct clips per view, 73 displayed timeline frames per clip, 2,190 native frames total. Verified playthrough, phases, pause, scrub, selection, replay, exact endpoint and no page errors.
- Final run IDs: oblique `a01c5ff5ae744d738a8dcf2eb63cc6bb`, side `fc5d51d64a6d423a942120138d9a66dc`, top `792d21a8a65747a7a536431ca77955a1`. Local evidence: `reports/arm-gallery/browser-final.log` and view JSON/screenshots.
- Wheel build passed six exact module/asset byte checks and installed-wheel imports, ten poses and canonical gallery page checks outside the source tree. Docker build/run was not verified.
- Exported existing oblique native frames to `reports/arm-gallery/ten-arms.gif`: 73 animated frames, 1600 x 526, 6.08 seconds, 9,928,739 bytes. Sampled start/strike images visually inspected; three distinct sampled poses (endpoint repeats start).
- These results validate the kinematic mechanisms, native rendering and playback only. Joint-rate, torque, tension, collision safety, ball contact and hardware feasibility remain unvalidated. The existing camera-only rally controller is unchanged.
