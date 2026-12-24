# Gazebo live rally

The opt-in Gazebo Jetty Docker profile now defaults to a live, two-sided rally
with two independent RGB-only `AutonomousReturnPeer` controllers and two
feedback-driven FANUC LR Mate 200iD arms. Launch is bounded (30 simulation
seconds and 24 accepted commands by default); no contact or ball telemetry is
used to trigger controller handoffs or retries. The MuJoCo application remains
unchanged. The previous one-sided app remains available with
`ping-pong-gazebo --single-return` with the matching legacy `return.sdf` world;
its camera/joint topics differ from the default two-arm rally world.

The page provides **Check both arms**, **Check ball bounce**, **Start rally**, and **Stop / hold**.
`GET /api/status` reports `clock`, `arms` keyed by `1` and `-1` (including
fresh measured feedback), four independent camera counters keyed by `side:camera`,
peer frame/command counters, and evaluator-only contact/telemetry records.
`POST /api/robot-check` requests a bounded movement diagnostic on each arm;
a published trajectory is not proof of movement. `POST /api/launch` starts the finite rally and issues one initial world-owned
serve; no launch/reset is sent between hits. `POST /api/reset` stops it, requests
measured-state holds, and explicitly resets the ball.

**Check both arms** commands a slow base-joint swivel from each measured starting
angle: +15°, −15°, then back to the starting angle. The other five joints hold
their starting targets. Each leg takes 1.5 simulation seconds and each target
has a 0.5-second pause, for 6 simulation seconds total; the ball stays parked.
Unpause Gazebo before pressing it. Targets outside sourced joint limits are
rejected rather than clamped.

The main page shows short action messages and compact per-arm motion status.
Full JSON and the detailed **Measured arm check** panel are inside the collapsed
**Technical diagnostics** section, with a bounded-height scroll area.
The detailed panel retains each arm's largest measured base-joint
excursion during the diagnostic, even after it returns to the start. Status
exports this under `arms[side].robot_check`: `phase`, `max_excursion_rad`,
`movement_detected` (threshold 0.005 rad), feedback timestamps and freshness,
and sample count. A finished check with no detected motion is reported honestly;
movement detection alone does not establish full ±15° tracking or a working rally.
Missing end feedback cannot mark a check finished. Stop/reset, rally start, and
simulation-clock resets clear the previous diagnostic report.


## Launch on Apple Silicon or AMD64

### Native collision configuration

The world explicitly selects DART. Its default contact handler multiplies the
two colliding materials' restitution coefficients; a table coefficient alone
does not make a ball with default zero restitution bounce. The ball now has a
unit material coefficient, and table/racket materials use fixed SDF restitution
(about 0.85447), giving that pair target rather than zero. These numbers were
carried over from the earlier provisional simulation baseline; they are not
measured ball/table/rubber properties. The bounce diagnostic now reads its
reference directly from the Gazebo SDF, without importing the MuJoCo world profile. Friction 0.3 remains a provisional rigid-contact baseline,
not identified rubber. The physics step is 0.25 ms; normal ball telemetry stays
on a 16 ms simulation-time cadence independent of iteration count.

This corrects a source-confirmed configuration defect. SDF contract tests do
not establish achieved native restitution, contact penetration, or real-time
performance under the full robot/camera load.

Source: [DART contact material combination](https://github.com/dartsim/dart/blob/v6.15.0/dart/constraint/ContactSurface.cpp).

### Native-only physics

All simulated dynamics in this Gazebo demo use native Gazebo systems: DART for
gravity, rigid-body motion and contacts, and the bundled JointTrajectoryController
for arm actuation. Restitution and friction come from static SDF materials. There
is no custom contact-surface callback, per-impact coefficient law, or external
force/torque calculation. The small project plugin only accepts explicit initial
launch/reset commands and publishes evaluator telemetry; it does not modify
ongoing flight or outgoing collision velocities. Launch initialization first
positions a stationary ball with gravity disabled, waits for native Physics to
retire its retained `WorldPoseCmd`, then enables gravity and applies one-shot
`WorldLinearVelocityReset` / `WorldAngularVelocityReset` components. These are
world-frame initial states, not body-frame velocity commands. The plugin reports
`launch_preparing` until release and `launched` only after initialization. This
avoids a retained pose command reorienting an already-spinning flight state.
See Jetty 10.8.0 [Physics update/command handling](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.8.0/src/systems/physics/Physics.cc)
and [Link setter frame semantics](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.8.0/include/gz/sim/Link.hh).

**Ball flight is ballistic: no air drag, Magnus lift or aerodynamic spin decay.**
Jetty's built-in LiftDrag/AdvancedLiftDrag systems are aircraft/airfoil models;
no verified native spin-aware sphere model is configured. They are not forced
into a sphere approximation. This deliberately trades aerodynamic fidelity for
the requested native-only world. Native contact friction can still couple ball
translation and rotation at impacts; there is no modeled rubber deformation.

The former custom Conti/SpinDOE force implementation, Inaba contact callback,
generated C++ data headers and their build targets have been removed. The retired
`PING_PONG_GAZEBO_AERODYNAMICS` environment variable must be unset; launch rejects
it instead of silently selecting a different model. Published source artifacts
and the independent Python literature models remain available for offline work,
but are not active Gazebo dynamics.

Telemetry reports `engine=dartsim`, `contact_profile=sdf-materials`, and
`aerodynamics_profile=none-native-only`. World telemetry/contact data remains
evaluator-only, never peer input. Camera estimation and return planning still
use their existing controller-owned predictor; they are not a second world
physics engine. Predictor/world parity and successful rallies remain unproved.

Native compilation, the isolated native gate and full robot/camera performance
must be checked on the deployment host. Local Python tests are not native
execution evidence. Sources: Jetty 10.8.0
[LiftDrag implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.8.0/src/systems/lift_drag/LiftDrag.cc)
and [AdvancedLiftDrag parameters](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.8.0/src/systems/advanced_lift_drag/AdvancedLiftDrag.hh).

### Measured ball-bounce checks

With the simulator unpaused and the rally stopped, **Check ball bounce** issues
one zero-spin drop with 30 cm initial bottom clearance over the table, holding
the arms and leaving both peers inactive. It retains incoming/outgoing vertical
velocity, restitution, rebound apex and penetration measurements. Normal status
shows only the short result; detailed gates remain in Technical diagnostics.
`POST /api/physics-check` accepts `clearance_m` from 0.1 to 0.6;
`GET /api/status` exposes `physics_check`. Launch acknowledgement and a velocity
reversal alone cannot pass: independent native ball/table contact evidence is
also required. Stop/reset or a simulation-clock reset clears the old report.

Run the one-drop deployed-runtime acceptance check inside the container:

```sh
docker compose --profile gazebo exec gazebo /opt/venv/bin/python -m ping_pong_sim.experiments.gazebo_physics_acceptance --url http://127.0.0.1:8081
```

This commands exactly one drop and always resets afterward. Numeric gates are
absolute restitution error ≤0.03 from the provisional reference, peak-height
error ≤max(1 cm, 5% of the ideal ballistic rebound), and penetration ≤4 mm. The
ideal peak is a numerical sanity reference; it does not calibrate a real ball
or table. The live native-only world has no aerodynamic forces. Missing/late evidence,
timeout, or a failed gate returns a nonzero exit; no successful-shot retry.

The Docker build runs an isolated native DART gate with the same ball/table
assets and no robot/camera rendering load: fixed 10/30/60 cm drops with separate
native Contact-system evidence and all existing numeric bounce gates, plus at
least 100 ms of contact-free native flight compared against independent
closed-form gravity-only motion (2 mm position, 0.02 m/s velocity limits).
Free-flight spin must remain constant within 0.02 rad/s. No custom callback count
is required because no custom contact callback exists. Native-only physics
metadata is required for every tested trial. Its
transport partition is private, its child server is bounded and cleaned up, and
failure includes the server log tail. This reduced gate does not establish
full-scene real-time performance, racket accuracy, or a successful rally.

Start Docker Desktop with Linux containers, then from the repository root:

	docker compose --profile gazebo up --build gazebo

Open **<http://localhost:8778>**. The page includes:

- A finite rally start, stop/reset, and bounded two-arm movement check.
- Four live rendered RGB feeds, two for each independent peer.
- Timestamped six-joint feedback and executor state for each arm.
- Camera/peer progress, actual clock, deadline rejection and lifecycle diagnostics.
- Evaluator-only physical hit, legal receive and opponent-table landing counts.
- A direct link to the native Gazebo desktop through noVNC.

The launch API accepts a reproducible seed; the page uses seed zero. Start rally
releases one zero-spin ball from world `[-1.1, y, 1.10]` m with
velocity `[4.0, vy, 1.0]` m/s. The seed varies only `y` (±0.15 m) and `vy`
(±0.1 m/s). Independent gravity-only geometry gives a low 1.151 m apex, at
least 0.060 m clearance over the net (including ball radius and net thickness),
and first table contact near `x=0.408` m after 0.377 s on the opposite half.
The HTTP launch regression checks net clearance before the first bounce,
opposite-half landing and bounded apex. The previous horizontal feed bounced
on the launching half; the earlier 4 m/s upward lob overshot the table.
These are fixed initial conditions, not trajectory corrections, outcome-screened
retries, a robot-performed regulation serve, or proof of a successful rally.
Native DART owns the rebound and all subsequent movement. The page does not
include the legacy single-return trajectory/error plots.

The native desktop is also available at
<http://localhost:8777/vnc.html?autoconnect=true&resize=remote>.
Unpause in Gazebo before launching. The ball is parked until a launch is
acknowledged by the native plugin. Use the page's reset button between trials;
resetting Gazebo's entire simulation clock stops the rally, invalidates queued
work and old joint feedback, and requests holds when fresh feedback arrives.

The first build installs Gazebo, builds a C++ system plugin, and installs the
project into a system-site-packages Python 3.12 venv. It can take several
minutes. The venv sees Ubuntu's apt-provided Gazebo transport bindings while
using the project's NumPy/SciPy dependencies.

Stop with Ctrl-C in the launch terminal. The ports bind to **127.0.0.1 only**.
The unauthenticated native desktop grants control of the container; do not
publish it or the command page on a public interface.

## Version, architecture and graphics

- **Jetty LTS**, supported through May 2031, on supported Ubuntu 24.04 binaries.
- Native ARM64 on Apple Silicon and native AMD64 on typical Linux/Windows hosts.
  No forced architecture emulation, privileged container or host X mount.
- Xvfb/Openbox/x11vnc/noVNC provide the native desktop in a browser.
- Mesa software rendering is selected for portability. This setup does not
  pass through the Apple GPU. Four rendered cameras and two arms add load; acceptable speed
  in the original smoke scene does not establish real-time performance here.
- ROS is not installed. Jetty's recommended ROS pairing is Lyrical/Ubuntu 26.04;
  Jazzy pairs with Harmonic instead.

Official references: [release support](https://gazebosim.org/docs/latest/releases/),
[Jetty packages](https://gazebosim.org/docs/jetty/install_ubuntu/),
[ROS compatibility](https://gazebosim.org/docs/latest/ros_installation/),
[Python transport](https://gazebosim.org/api/transport/15/python.html).

## Live timing and runtime acceptance

Both peers reuse the existing camera-only incoming-flight, estimation, receive
policy and preparation channels. The arm executor validates measured-state-seeded
FK/IK paths against sourced joint position/speed bounds. It publishes staging
only before commitment; the final strike requires the same update, segment and
plan. Axially equivalent racket roll is retained to avoid unnecessary wrist motion.
Gazebo arm prepositioning uses the available interval up to the original 40 ms
strike cutoff, rather than compressing every approach into the floating-racket
180 ms default. Neither the hit time nor the sourced joint-speed limits are
extended. The full approach/strike/brake/recovery path and publication-time
measured-state transition must still pass those limits. A speed rejection now
identifies the offending joint, required/allowed rad/s, and motion phase.
This avoids an unnecessary staging speed spike; it does not establish that a
camera-selected target or deadline is reachable. The offline motion default is
unchanged. Approximate dynamics do not establish hardware feasibility or collision clearance.

The live peer rounds its absolute commitment cutoff down to the 16 ms native
telemetry clock grid (16 iterations at the world asset's 1 ms step). This can
commit earlier and preserves at least the original 40 ms strike buffer. Events
are never dispatched before their selected cutoff. Measured computation is not
charged again as synthetic simulator time. Missed clock ticks, stale feedback,
speed violations or expired publication headroom reject the stroke. Native
trajectory headers have 2 ms transport headroom while absolute hit deadlines
remain unchanged; this margin is not a measured transport-latency guarantee.

Run the bounded motion gate inside the running container:

```sh
docker compose --profile gazebo exec gazebo /opt/venv/bin/python -m ping_pong_sim.experiments.gazebo_live_acceptance --url http://127.0.0.1:8081
```

It requires advancing clock/cameras/feedback and actual measured joint changes
on both arms. A publication acknowledgement alone cannot pass. Add `--rally`
for the separate physical-count gate: four alternating hits, four legal
single-bounce receives, and three opponent-table landings in one continuous
launch. Timeout or insufficient evidence exits nonzero; cleanup resets/holds
the demo. These counts do not establish target accuracy or material calibration.
Neither gate has been executed against native Gazebo in the authoring environment.

## Legacy one-sided profile details

The remaining controller, physics, performance and verification notes below
were written for the retained single-return profile. They do not describe a
verified two-sided native rally; native rally acceptance is still a separate
runtime gate.

## Controller and physical-execution boundary

The estimator and planner receive **RGB-derived bearings, supplied camera
calibration, and simulation timestamps**. The motion executor additionally
receives measured six-joint positions/velocities from Gazebo to seed and report
arm motion. This joint feedback is not ball truth. The controller does not
receive launch position, velocity, spin, world ball pose, contact events or
measured ball outcome as estimator/planner inputs. Launch configuration
belongs to the external world owner. Native plugin acknowledgement opens a
finite four-second capture window for that trial.

Two fixed 320 × 240 cameras run at 30 Hz. The adapter checks capture timestamps,
pixel format and row stride, and uses the existing orange-ball detector and
multi-view estimator. All unique delivered captures admitted to the trial are
processed FIFO and retained in chronological capture order. Only repeated
solver requests are coalesced. A user reset/relaunch explicitly cancels the old
trial; cancelled queued work is counted. Camera preview replacement is
independent of controller acquisition. Transport/sensor loss before delivery is
not guaranteed absent.

After enough observations, the estimator predicts a free-flight receive
opportunity near the +X end. The existing return planner and frozen contact law
choose a stroke toward [-0.8, 0.2, 0.78] metres at a fixed post-hit time. This is
an initial **free-flight interception**, not a regulation receive-after-bounce
policy. Observed bounce segmentation and multi-round rally control are future
work. The seed varies the incoming lateral launch, without screening outcomes.

Measured computation consumes actual wall time while Gazebo continues running;
there is no hidden virtual-time allowance or automatic pause during solving.
The final dispatch checks the current simulation clock and rejects late plans.
Receiving opportunities are screened first against the shoulder-centered
outer-reach sphere (sum of sourced link offsets plus racket-center adapter),
then at most three time-spaced predicted candidates are tried. Every selected
plan still needs full bounded IK and sampled joint-speed feasibility for the
whole approach/strike/recovery; failures move to a later candidate only while
its simulation deadline allows. The sphere is only a necessary reach filter,
not an IK or collision guarantee. The opening feed now clears the net before
its first table contact on the opposite half; the former lob-based 0.80–0.89 s
reach estimate no longer applies.
Receiving-arm reachability and post-bounce interception need native execution
evidence; the initial-flight geometry check does not establish either.

The bounded IK trajectory is published as `gz.msgs.JointTrajectory` to
`/model/fanuc_lrmate200id/joint_trajectory`; Gazebo Jetty's standard
`JointTrajectoryController` actuates the six joints. `JointStatePublisher`
publishes measured positions, velocities and effort on
`/ping_pong/fanuc/joint_state`. The rally retains up to 256 timestamp-ordered joint
samples per arm (over five seconds at the native 50 Hz rate). Joint packets
arriving up to 20 ms ahead of the observed clock are buffered until clock
catch-up; older packets cannot replace newer causal feedback. Each executor
reads feedback at or before its captured planning/dispatch time, even if another
clock callback arrives between those reads. The 250 ms maximum feedback age,
future-data rejection and original strike/deadline gates remain enforced.
Rejections distinguish stale feedback from future-dated feedback and include
the time difference. Clock reset clears both histories and pending samples.
Commands use absolute simulation start times.
The Jetty controller applies successive waypoint targets (it does not spline
interpolate), so the adapter sends dense, ordered points and rejects IK/limit
failures instead of clamping or stretching links. Controller progress is not
physical tracking completion; the page reports measured joint state separately.

The racket is rigidly fixed to link 6; no standalone or floating racket is
commanded. Reset/relaunch replaces any active trajectory with a measured-state
hold when fresh feedback is available. A launch is refused until that hold can
be published; reset reports a pending hold and sends it on the next fresh
feedback sample when state was unavailable. Explicit initial ball launch/reset
commands and telemetry remain owned by the small lifecycle plugin. All subsequent
dynamics are native DART; the plugin applies no aerodynamic forces. During a stroke, **no outgoing ball velocity is injected
and neither the ball nor arm joint positions are teleported per timestep**.

The selected ROS-Industrial LR Mate geometry and joint position/speed limits
are sourced from revision
`d8f42bd73584b255df87098395512538882caea1`. The community model
`LICENSE` and `PROVENANCE.txt` ship with the model. It is a trial candidate; the
exact photo model is unconfirmed. Vendor dynamic data was unavailable, so
positive link masses, diagonal inertias and bounded efforts are an explicitly
approximate simulation profile, not FANUC specifications or certified limits.
This is a Gazebo joint-command/feedback integration, **not** a FANUC hardware
driver and not a ROS 2 control implementation. No hardware or safety validation
is implied.

## Physics scope and interpretation

This world is independently versioned in
src/ping_pong_sim/data/gazebo/return.sdf. It is not equivalent to the canonical
MuJoCo world profile:

- Table surface Z is **0.76 m**, versus the canonical MuJoCo table-origin frame.
- A 0.25 ms physics step, 40 mm/2.7 g thin-shell ball, solid net and provisional
  friction/restitution settings are used. Contact-engine support must be
  checked at runtime; specified SDF values are not measured restitution.
- Flight is gravity-only. Air drag, Magnus lift and aerodynamic spin decay are
  absent in the native-only world. The lifecycle plugin never imports the
  controller or uses its proposed outgoing state.
- Gazebo contact is not fitted to the frozen controller law. Their mismatch
  can cause misses, different outgoing trajectories, net hits or large errors.
- The fixed racket face has an 85 mm radius and 6 mm half-thickness. Joint position and speed bounds follow the sourced URDF; effort limits, inertias and link masses are approximate. Collision-free planning and hardware feasibility are not certified.

A sent plan is not a hit. The evaluator uses native Contact-system reports and sampled
world telemetry separately from control. Landing is the first observed table
contact after a racket contact; its side and XY error are reported. The measured
error at the planner's requested target time is a separate metric, linearly
interpolated between telemetry samples. Neither implies 50 mm accuracy or
physical material validation. Native contacts/telemetry are sampled evidence;
missing reports must not be interpreted as proven absence of contact.

## Performance and diagnostics

The page estimates real-time factor from simulation-time advance per wall-clock
second. For native statistics:

	docker compose --profile gazebo exec gazebo gz topic -e -t /world/ping_pong_return/stats

For native plugin state and command-rejection reasons:

	docker compose --profile gazebo exec gazebo gz topic -e -t /ping_pong/telemetry

Stop a topic viewer with Ctrl-C. Use
	docker compose --profile gazebo logs gazebo
for plugin loading, rendering or Python import errors. The command page also
reports image-format errors and controller failures. If launch remains awaiting
acknowledgement, inspect whether the native plugin loaded and the world is
unpaused. If cameras are absent, inspect the Sensors system/Ogre2 logs.

To compare server-only physics/sensor cost without the desktop or controller:

	docker compose --profile gazebo run --rm --no-deps gazebo gz sim -s -r -v 3 /opt/ping-pong-gazebo/return.sdf

This still includes camera sensors and may need a rendering display. It is not
an entirely graphics-free benchmark. For the retained original physics-only
smoke world (no cameras):

	docker compose --profile gazebo run --rm --no-deps gazebo gz sim -s -r -v 3 /opt/ping-pong-gazebo/smoke.sdf

The old smoke desktop is retained for troubleshooting:

	docker compose --profile gazebo run --rm --service-ports gazebo supervisord -c /opt/ping-pong-gazebo/desktop.conf

Stop the normal service first to avoid port conflicts. To remove just the
stopped normal container, run
	docker compose --profile gazebo rm -f gazebo

## Verification status

Functional tests exercise RGB decoding, supplied calibration, frame history,
joint-trajectory conversion, feedback gating, lifecycle isolation, independent scoring
and HTTP behavior. Static tests cover SDF/plugin/container contracts. These
checks do not establish a successful native build or physical single return.

Docker, the Gazebo SDK and a native compiler are absent in the authoring
runtime. The new plugin compilation, installed-image import, JTC model loading, GUI/camera
rendering, physical strike/outgoing flight and real-time factor therefore
remain **unverified runtime gates**. The earlier smoke desktop was reported
working on the user's Apple Silicon Mac; that does not validate this new load.

The image selects current Jetty-family apt packages at build time. It is not
a fully digest/package-lock reproducible image.
