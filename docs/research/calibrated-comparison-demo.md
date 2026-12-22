# Baseline versus calibrated contact demo

Run from repository root (the benchmark scenario generator is a root harness):

DISPLAY=:98 MUJOCO_GL=glfw PYTHONPATH=src:. OPENBLAS_NUM_THREADS=1 PORT=8768 .venv/bin/python -m ping_pong_sim.demos.calibrated_comparison --host 127.0.0.1

On a headless machine start Xvfb :98 -screen 0 1920x1080x24 -nolisten tcp.
This host lacks working EGL
and xvfb-run requires unavailable xauth; a direct local Xvfb server works.
Use an existing display if available. Do not modify physics to render.

Portal: Control UI → Portals → Baseline vs calibrated ping-pong (port8768).
A worker browser test proves local playback, not requesting-viewer reachability.
Never publish portal bearer URLs. This demo remains available while its process
and portal route are alive; portals do not survive Gateway restarts.

Both panes use identical known incoming state, full original target,1400-slot
budget and same direct planner seed. Left ContactLaw(.8,.3),right frozen
CalibratedContactLaw read from src/ping_pong_sim/data/models/calibrated-contact.json.
Both plans finish before either world run; no search access to MuJoCo. Frozen
parameters never refit per shot. Each native-rendered world is independently
stepped with unchanged table,net,gravity,aerodynamics. Green predictions remain
collision-free and can disagree after table/net events. Cyan/orange full actual
paths stay visible while paused. Yellow target cross is shared.

The shared clock spans -.05 to1.5s,151 buffered paired native frames. Playback
uses requestAnimationFrame; Pause,Scrub,Replay,rate and camera controls are shared.
Landing error at first table contact is distinct from3D position error at the
original requested time. Net and clean-return outcomes are explicit, including
cases where calibration does not help. No hardware/camera/arm/realtime claim.

Shot index0–323 walks the original factorial scenario harness, including requested
speed3–12m/s and arbitrary-axis spin replicates. Defaults to0 (not success-filtered).
New shot increments index and wraps; Load shot accepts an explicit index. Scales
can be edited and Re-solve uses the same original scenario. Comparison frames
buffer on demand for each camera,so first loading/camera switch can take time.

Tests:
DISPLAY=:98 TEST_NATIVE_RENDER=1 MUJOCO_GL=glfw PYTHONPATH=src:. .venv/bin/python -m pytest -q tests/integration/demos/test_calibrated_comparison.py tests/integration/demos/test_solver_comparison.py
node tools/validation/browser/verify_calibrated_demo.cjs
.venv/bin/python -m ping_pong_sim.experiments.contact.export_calibrated_demo_preview

Browser verification checks actual displayed frames advance on both halves,
pause holds the frame, scrub changes native pixels in both halves, replay
advances, shared time matches,contacts occur and browser errors are absent.
Report in reports/calibrated-demo-2026-12-01/browser-verification.json.

Verified2026-12-01:19 tests passed including native render checks for new and
existing demos. Browser verified151frames,actual left/right pixel changes,
pause,scrub,replay,shared time,one contact per world and no page errors.
Default shot0 landing error:baseline11.72cm,calibrated1.70cm;both clean returns.
Screenshot visually inspected. Requesting viewer access still needs confirmation.
