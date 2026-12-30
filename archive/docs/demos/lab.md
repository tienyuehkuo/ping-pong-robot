# Ping-Pong Lab (deprecated)

**Deprecated as of 2026-12-22.** The former default Ping-Pong Lab demo is retained for historical reference and regression/research use. It is no longer the recommended project demo. The default Compose launch opens the current project demo, which is actively being developed. The lab remains available through its explicit launcher; its URLs and experiment implementations are unchanged; no demo code or saved results are removed.

## Running the retained application

The default `docker compose up --build` serves the [current project demo](minimal-rally.md). To run this retained lab, stop that server to free port 8776, then run from repository root:

```sh
docker compose build
docker compose run --rm --service-ports --entrypoint ping-pong-lab ping-pong-app --host 0.0.0.0 --port 8080
```

Open http://localhost:8776. Local installed alternative: `ping-pong-lab --port 8776` (or `python -m ping_pong_sim.demos.lab_app`). Headless Linux requires OSMesa and `MUJOCO_GL=osmesa`; an Xvfb/GLFW software-rendering display is another supported native path.

The default screen shows one camera-driven return: choose a scenario, Run return, then play/pause/replay/scrub. Target coordinates are in a collapsed Target section; seed, image stress and timing are in Advanced settings. Processing time blocks stay visible directly below the video, synchronized with its playback clock. Camera feeds and the full audit are in collapsed Diagnostics. Physical contact, physical target error and target success summarize the complete recorded run, not the current playback instant. The target remains a 3D position at a specified time, **not** a table landing.

[Research tools](http://localhost:8776/lab/research/) separates camera, timing, table and historical comparison experiments, with short scope explanations. Experimental scheduling is exposed only via `/lab/return/?research=1`. Returning to the normal demo resets scheduling to the established defaults even if the tab previously used research modes; other shared settings remain preserved. Recordings/export and component navigation are under “Recordings and research navigation”.

The research selector mounts real experiment pages on the **same server**; no iframe, proxy or second process. Native backends are called directly. Seed, case, image stress, timing delays, queue policy, return target and playback speed are kept in this browser tab while switching. Settings that do not apply to a component remain in its config and are explicitly marked as unapplied. Views of the same experiment share the native viewer's single clock, pause, replay and scrub controls. Historical solver comparison retains two simultaneous native interaction videos and shared camera switching.

## Experiments and boundaries

- **Physical camera return:** RGB → estimate → target solver → prescribed moving racket → actual collision → passive outgoing RGB. No privileged truth enters the controller. Unlimited racket placement/speed, not a robot actuator demonstration.
- **Simple rally:** two independent mirrored return peers in one continuous native world; finite alternating live-RGB windows with measured callback costs and modeled lane overlap, not process/IPC throughput. [Scope and acceptance](rally.md).
- **Camera:** same RGB scene/seed/case/stress, prefix estimation, no queue/deadline execution.
- **Timing:** shared scene and settings, measured controller costs plus configured delays. Ideal contact-point diagnostic; explicitly not a physical return. Timestamp-ignored diagnostic remains labeled here, not promoted into the main return.
- **Table:** independently stepped production RGB table scene, four case families by case modulo 4. Measures actual contact onset, incoming and outgoing velocity/spin, and effective restitution. No analytical rebound injection; aero disabled to isolate contact. Seed/image stress do not affect this measurement.
- **Historical comparison:** simultaneous finite-difference/backprop incoming/contact/outgoing interaction. Historical world frame (table z=.76 m) and contact friction, omniscient initial state, calibrated contact predictor, independent target generator; seed = shared seed + case. Common timing/stress/return target are retained but not applied. This is not the camera-return controller. Calibration/prediction is not experimentally established truth.

The common immutable `WORLD_PROFILE` defines production table contact, dimensions and timestep. Exports include actual backend settings alongside common configuration; do not infer that every backend has identical controller approximations or state sources.

## Recording and export

Each successful Generate creates a unique run ID; generating another run preserves older frames within the eight-run retention window. “Export recorded run + provenance” downloads full JSON including input config, profile, SHA-256 hashes, UTC timestamp, experiment deviations, measured outputs and timing traces. “Recorded runs” lists this server's in-memory runs. API: `GET /api/config`, `GET /api/runs`, `GET /api/runs/<id>`. Frames reference immutable run revisions. Recordings/frames remain **in memory until server exit**, with no disk persistence; only the latest eight runs retained (oldest is evicted); export needed records and restart between long sessions. Export does not include PNG/JPEG frame buffers.

Offline generation and rendering can be slow. The single native graphics thread serializes requests; this is a local research application, not a multi-user/hard-real-time service. Bind to localhost by default.

## Ten arm movement concepts

Open [/lab/arms/](http://localhost:8776/lab/arms/) for [ten distinct ping-pong mechanisms](arms.md), synchronized native kinematic animations, three views and recorded exports. This separate viewer does not run or replace the camera-return/rally controller.

## Verification

[Recorded acceptance results and limits](../reports/integrated-lab-20261209.md).

```sh
python -m pytest -q tests/integration/demos/test_lab_app.py
TEST_NATIVE_RENDER=1 MUJOCO_GL=osmesa python -m pytest -q tests/integration/demos/test_lab_app.py
cd tools/validation && npm ci --include=dev
DEMO_URL=http://127.0.0.1:8776 node verify_lab_app.cjs
```

The simplified-screen acceptance is `DEMO_URL=http://127.0.0.1:8776 node tools/validation/browser/verify_simple_return.cjs` (from the repository root with Playwright installed or `PLAYWRIGHT_MODULE` set). It checks collapsed defaults, stale experimental-setting reset, physical outcome labels, native playback/pause/scrub, target/timing preservation, exports, diagnostic access, research navigation and a narrow viewport.

The broader browser check covers five experiment modes, top-level navigation, config and numeric playback-rate preservation, native progression, pause/scrub/replay, JSON download, simultaneous solver views, report focus and camera reload. It saves table/comparison screenshots under ignored `results/lab-acceptance/` for visual inspection. Docker image builds run installed-wheel app and world-profile tests outside the source tree. Container execution must be reported separately from local/native verification.
