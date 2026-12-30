# Incoming-ball interception demo

This integrates the existing forward flight, inverse flight and inverse contact
solvers into one ideal-racket experiment, not an autonomous robot controller.

## Run

Install the project dependencies, then:

```bash
python -m ping_pong_sim.demos.interception_demo --port 8766
# Browser: http://localhost:8766
python -m ping_pong_sim.demos.interception_demo --headless --seed 7
python -m ping_pong_sim.demos.interception_demo --headless --mode arbitrary --seed 11
```

## 64 ms experimental flight search

Use the same full interaction demo with a coarser controller integration step:

```sh
PYTHONPATH=src python -m ping_pong_sim.demos.interception_demo --compare-solvers --flight-dt 0.064 --port 8770
```

Open http://localhost:8770. Both gradient methods use 64 ms search and unchanged
1 ms verification; both independently execute their solved racket hits in MuJoCo.
For a single backprop view omit --compare-solvers and add --gradient-mode backprop.
Single-view mode retains the legacy baseline contact law; comparison mode uses
the frozen calibrated law for both views. These are not pure-flight benchmark
cases and model-target success is not an exact MuJoCo-target guarantee.

Export a calibrated single-backprop native-rendered replay (requires a working
MuJoCo rendering backend, e.g. EGL where supported):

```sh
PYTHONPATH=src MUJOCO_GL=egl python -m ping_pong_sim.experiments.contact.render_64ms_demo --output reports/demo-64ms --seed 7
```

The exporter writes demo-64ms.gif, diagnostic frames and report.json. It uses
the existing renderer and actually stepped incoming/racket/rebound interaction.
It does not feed MuJoCo execution back into search. As of 2026-12-04, flight search defaults to 64 ms; verification remains 1 ms.
On the development host EGL was unavailable; the export used MUJOCO_GL=glfw
with a temporary Xvfb display instead. An interactive desktop can use GLFW directly.

For a source checkout without an editable install, prefix with PYTHONPATH=src.
Native rendering needs a working display or graphics backend. This host lacks
OSMesa; verification uses GLFW with Xvfb. Set DISPLAY to a running virtual display
when headless; do not assume MUJOCO_GL=osmesa works everywhere.

The default binding is loopback; --host 0.0.0.0 is explicit network exposure.
In Docker, override the existing entrypoint with python -m
ping_pong_sim.demos.interception_demo --host 0.0.0.0 --port 8766 and publish that port.
Docker execution needs separate verification on a host with a Docker daemon.

## Pipeline and clocks

1. Generate an incoming ball traveling toward positive x. Use its known initial
   state directly: camera estimation is deliberately absent.
2. Forward-predict its full position, velocity and spin at elapsed 140 ms.
   A separate 30 ms reaction delay leaves 110 ms of ideal approach time.
3. Generate a desired opposite-side position, velocity, spin and elapsed
   post-hit arrival time. In reachable mode these come from a valid analytical
   witness hit plus flight; the witness is NOT passed as a solver warm start.
   Independent-random mode samples the requested state independently.
4. Inverse-flight search finds a candidate launch at the predicted interception
   position. Its result may be best-effort or absent.
5. Exact contact inversion checks compatibility; the existing bounded contact
   search finds a verified best encountered approximation if needed. It does not
   silently replace the original requested target or claim global optimality.
6. Prescribe the solved disk orientation and translation. The disk is parked
   away before the reaction delay and placed on the planned approach afterward.
   This is an ideal free-racket boundary condition, not a feasible arm trajectory.
7. MuJoCo steps the original incoming ball, moving racket, collision and all
   subsequent flight. ONLY the initial ball state is assigned. Neither the
   inverse-flight launch nor the analytical rebound is assigned to the ball.

Replay t=0 is the SCHEDULED interception instant, not a shifted actual impact.
Reaction delay is a scenario assumption, not measured planning latency; planning
is offline and may take seconds. This is not a real-time controller.

## Physics and visualization

Execution has gravity, provisional drag/Magnus/spin decay and finite racket,
table, net and floor collisions. Aerodynamic force law is shared with prediction,
but integration/contact are independently stepped in MuJoCo. Shared assumptions
are not independent experimental validation. The analytical instantaneous law
and MuJoCo compliant law differ; disagreement is retained and measured.

Native MuJoCo rendering shows a regulation-size table, moving racket and ball:
- Cyan/orange: full simulated incoming/rebound paths, including while paused.
- Pale blue dashed: predicted incoming free flight.
- Green dashed: analytical contact replay followed by predicted free flight.
- Magenta dashed: inverse-flight plan, NOT the independently requested trajectory.
- Yellow cross: original requested target position.

A target is a state at an instant, not a unique full trajectory. Both green and
magenta overlays are collision-free predictions; they do not replay table bounces
or make a net-clearance promise. Actual table/net collision events are reported.
Native images are buffered and displayed with requestAnimationFrame, with pause,
scrub, replay, rate and camera controls. Re-solving keeps the same initial state
and original target while changing the four velocity/spin error scales.

## Diagnostics and limits

The report separates flight search, exact compatibility, approximate contact
search, actual contact occurrence, incoming prediction errors at actual onset,
scheduled contact position/time error, outgoing velocity/spin error, and target
position/speed/direction/spin errors at requested and planned times. Target state
sampling uses interpolation between recorded physics samples. Evaluating at the
requested time has zero time-objective error by construction; it does not imply
that the ball reached the target then. Position and the other state errors matter.

First post-hit table landing and net hits are observations within the finite
recorded horizon only. No landing is reported as unknown, not a successful shot.
Full rally legality, robot-arm feasibility, camera tracking, calibrated rubber,
real-time throughput and experimental accuracy are not established. Reachable
means under the analytical model, not guaranteed convergence or MuJoCo accuracy.

## Verification commands

```bash
TEST_NATIVE_RENDER=1 PYTHONPATH=src python -m pytest -q tests/integration/demos/test_interception.py
NODE_PATH=/app/node_modules CHROMIUM_PATH=/path/to/chrome node tools/validation/browser/interception_browser_check.cjs http://127.0.0.1:8766
PYTHONPATH=src python -m pytest -q
```

The browser check exercises distinct native-frame progression, actual contact,
pause/scrub/replay, cameras, same-target reweighting and independent random shots.
Rendering acceptance is separate from HTTP availability. Local browser testing is
not proof that a remote requesting viewer has received a working preview.

## Seeded integration observations (2026-11-30)

Five independently executed shots were measured, not treated as a success-rate
estimate. Reachable seeds 1, 7 and 19 each produced one actual racket contact,
no recorded net hit and a first table landing on the opposite side. Actual
position errors at the original requested instant were 7.03, 8.80 and 6.40 cm.
Both inverse stages met their analytical tolerances; the independently stepped
MuJoCo results did not meet every requested state tolerance. This is model
mismatch evidence, not an exact-target success claim.

Independent-random seeds 11 and 23 produced best-effort flight/contact plans,
with actual position errors of 36.91 and 38.77 cm. Seed 11 had no table landing
observed within the recorded horizon (unknown, not success); seed 23 landed on
the opposite side. Neither recorded a net contact in that horizon. These are
representative diagnostic cases, not evidence that arbitrary targets are feasible.

Final numerical verification on this implementation: full suite **347 passed,
11 skipped, 1 expected failure** (139.22 s); focused integration suite with native
GLFW rendering under Xvfb **14 passed** (17.44 s). The 11 skipped cases are not
claimed verified by the full-suite run; the separate native integration run
explicitly exercises this demo's rendering. Docker execution remains unverified.

Final browser acceptance also passed against the final code: 121 buffered native
frames, continuous distinct-frame progression, pause/scrub/replay, side/top
cameras, same-target error-scale changes, independent-random new shots and no
page errors. Before/after paused screenshots were visually inspected. The server
and virtual displays were scoped to verification and stopped afterward.
