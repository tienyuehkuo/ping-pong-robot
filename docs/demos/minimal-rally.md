# Minimal random rally demo

From the repository root:

```sh
docker compose up --build
```

Open http://localhost:8776. The page contains only **Generate random demo** and
one native-rendered viewport. It starts idle. Click the button to generate a
new random rally; playback starts automatically and stops on the final recorded
frame. Click again for another random run. There are no settings, playback
controls, diagnostics, headings or lab navigation.

Generation can take several minutes. The button shows `Generating…` and stays
disabled until the simulation and all frames are ready. If generation or image
loading fails, the same button shows a retry label; its tooltip gives the error.
No automatic retries select a more successful outcome.

## Reused simulation

The page calls the existing camera-only rally backend unchanged, with a fresh
random seed and a random receive-gallery case (all twelve families and both
directions). It uses clean RGB, a six-second controller window (plus the existing
outgoing-flight recording tail) and the existing eight-command budget. Controller timing, physics, persistent rackets and offline
six-axis arm rendering remain the existing implementation. Random scenarios can
miss or stop exchanging; continuous multi-round success and 50 mm return accuracy
remain unresolved. See the [rally scope and evidence](rally.md).

Rendered frames are buffered before playback and displayed with
`requestAnimationFrame` at recorded timestamps. Generation runs on the server's
single native graphics thread. The latest successful run is retained in memory;
the next successful generation replaces it. Restarting the server clears it.
This is a local demo, not a multi-user service.

## Launchers and routes

The existing `ping-pong-blank --port 8776` console command and
`python -m ping_pong_sim.demos.blank_app --port 8776` now serve this minimal page;
their names are retained from the empty-page baseline. Native Linux execution
requires OSMesa and `MUJOCO_GL=osmesa`. The Docker image configures these.

- `GET /`: button and viewport, without automatic generation.
- `POST /generate`: one random existing-backend rally; returns its run ID,
  settings, duration and frame timestamps.
- `GET /frame?revision=<run-id>&index=<frame-index>`: immutable recorded PNG.
- `GET /health`: `ok`, preserving the container health check.

The default server does not mount `/lab/` or the full Lab API. The deprecated lab
and its full rally viewer remain available through the
[explicit lab launcher](lab.md#running-the-retained-application). Stop the default
server first to free port 8776.
