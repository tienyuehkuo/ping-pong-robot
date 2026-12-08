# Inverse racket interaction demo

Install dependencies, then run:

```bash
python -m ping_pong_sim.demos.inverse_contact_demo --host 0.0.0.0 --port 8765
```

Open http://localhost:8765. The default CLI binding without --host is loopback.
The existing Dockerfile selects CPU-only OSMesa, so its entrypoint must be overridden:

```bash
docker build -f docker/Dockerfile -t ping-pong-robot .
docker run --rm -p 127.0.0.1:8765:8765 --entrypoint python ping-pong-robot \
  -m ping_pong_sim.demos.inverse_contact_demo --host 0.0.0.0 --port 8765
```

Docker execution must be checked on a host with an accessible Docker daemon; do
not infer it from non-container rendering tests. The Dockerfile now runs interaction
and headless native-render tests during image build, failing the build if either
breaks.

## Actual interaction, not predictor substitution

The inverse solver chooses the racket normal and translating local surface
velocity. A separate MuJoCo free sphere and finite moving racket are initialized
before nominal contact. MuJoCo then steps the collision; the analytical outgoing
velocity/spin are **never assigned to the simulated ball**. Native recorded
positions, orientations and moving-racket transforms drive the displayed replay.

Full paths remain visible while paused: cyan is simulated incoming, orange is
simulated rebound, dashed magenta is the unchanged requested outgoing trajectory.
The native blue racket has a handle to make its orientation and translation clear.
The contact recorder reports contact occurrence and measured outgoing velocity,
spin and target errors separately from the analytical inverse prediction.

The compliant MuJoCo contact law and instantaneous analytical law are different
models. Analytically reachable does not mean exact in MuJoCo; disagreement is
reported rather than removed. Gravity and aerodynamics are disabled for this
short collision-isolation demo, including the straight target reference.
No calibrated-rubber, experimental-ground-truth or robot-arm feasibility claim.

## Continuous playback

The old 500 ms image polling is removed. Each shot/camera buffers 85 native
MuJoCo JPEG frames before playback. requestAnimationFrame displays the decoded
images locally, without a network request on every frame. Default 0.2x slow motion
provides approximately 60 distinct recorded images per playback second. Initial
buffer generation can take time on software renderers; the page explicitly says
when it is preparing versus ready. Display cadence depends on the browser/device.

Pause, replay, scrub, rate and camera controls are supported. Re-solve same shot
changes the four positive error scales while preserving the incoming state and
requested target. New shot generates a separate seeded reachable or independently
random 3D target. Targets are never silently replaced with achievable states.

## Verification

Run numerical and demo tests with pytest. Native rendering additionally requires a
supported graphics backend and TEST_NATIVE_RENDER=1. Browser playback acceptance:

```bash
NODE_PATH=/path/to/node_modules node tests/inverse_contact_browser_check.cjs http://localhost:8765
```

The browser check requires playwright-core and an installed Chromium (optionally
set CHROMIUM_PATH). It checks sustained distinct native-frame progression, actual
contact, pause/scrub/replay, camera changes, same-target reweighting and new shots.
