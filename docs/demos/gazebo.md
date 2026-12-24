# Gazebo camera-driven single return

The opt-in Gazebo Jetty Docker demo now has a live camera/controller integration.
It attempts one return with a directly driven racket; the robot arms are not
connected. The default MuJoCo application is unchanged.

## Launch on Apple Silicon or AMD64

Start Docker Desktop with Linux containers, then from the repository root:

	docker compose --profile gazebo up --build gazebo

Open **<http://localhost:8778>**. The page includes:

- Launch/relaunch with a reproducible seed, plus reset.
- The native Gazebo desktop embedded through noVNC.
- Both live rendered camera inputs.
- Controller stage, frame counts, FIFO backlog and measured real-time factor.
- Camera-estimated incoming flight, predicted contact/outgoing path and measured
  Gazebo trajectory in separate labelled top/side plots.
- Actual racket contact, outgoing X velocity, first post-strike table contact,
  measured landing XY error and a separate target-time position error.

The native desktop is also available at
<http://localhost:8777/vnc.html?autoconnect=true&resize=remote>.
Unpause in Gazebo before launching. The ball is parked until a launch is
acknowledged by the native plugin. Use the page's reset button between trials;
resetting Gazebo's entire simulation clock through its native GUI is outside
this finite-trial adapter's lifecycle.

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
  pass through the Apple GPU. Two rendered cameras add load; acceptable speed
  in the original smoke scene does not establish real-time performance here.
- ROS is not installed. Jetty's recommended ROS pairing is Lyrical/Ubuntu 26.04;
  Jazzy pairs with Harmonic instead.

Official references: [release support](https://gazebosim.org/docs/latest/releases/),
[Jetty packages](https://gazebosim.org/docs/jetty/install_ubuntu/),
[ROS compatibility](https://gazebosim.org/docs/latest/ros_installation/),
[Python transport](https://gazebosim.org/api/transport/15/python.html).

## Controller and physical-execution boundary

The controller receives **only RGB captures, supplied camera calibration, and
simulation timestamps**. It does not receive the launch position, velocity,
spin, world ball pose, contact events or measured outcome. Launch configuration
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
The full preparation/strike/brake/recovery trajectory is published once with
absolute timestamps and executed in Gazebo physics steps, independent of Python
message-loop jitter. The native executor rejects stale/trial-mismatched data.

Racket motion uses a massive gravity-free cylinder driven by velocity commands
and bounded pose feedback. It is not a robot-arm or motor model. Contact-point
geometry includes the ball-radius/racket-thickness offset. During a stroke,
**no outgoing ball velocity is injected and neither the racket nor ball is
teleported per timestep**. Reset and launch are explicit state initialization.
Tracking clipping is reported by the native status field.

## Physics scope and interpretation

This world is independently versioned in
src/ping_pong_sim/data/gazebo/return.sdf. It is not equivalent to the canonical
MuJoCo world profile:

- Table surface Z is **0.76 m**, versus the canonical MuJoCo table-origin frame.
- A 1 ms physics step, 40 mm/2.7 g thin-shell ball, solid net and provisional
  friction/restitution settings are used. Contact-engine support must be
  checked at runtime; specified SDF values are not measured restitution.
- The native plugin independently applies drag, Magnus lift and spin decay
  with the provisional aerodynamic coefficients used by the project. It never
  imports the controller or uses its proposed outgoing state.
- Gazebo contact is not fitted to the frozen controller law. Their mismatch
  can cause misses, different outgoing trajectories, net hits or large errors.
- The racket has an 85 mm radius and 6 mm half-thickness; there are no hardware
  reach/joint/motor limits or collision-free planning guarantees.

A sent plan is not a hit. The evaluator uses the 1 kHz contact stream and sampled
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
controller dispatch and late rejection, lifecycle isolation, independent scoring
and HTTP behavior. Static tests cover SDF/plugin/container contracts. These
checks do not establish a successful native build or physical single return.

Docker, the Gazebo SDK and a native compiler are absent in the authoring
runtime. The new plugin compilation, installed-image import, GUI/camera
rendering, physical strike/outgoing flight and real-time factor therefore
remain **unverified runtime gates**. The earlier smoke desktop was reported
working on the user's Apple Silicon Mac; that does not validate this new load.

The image selects current Jetty-family apt packages at build time. It is not
a fully digest/package-lock reproducible image.
