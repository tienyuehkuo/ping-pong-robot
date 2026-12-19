# Camera-driven table-tennis robot demo

A runnable MuJoCo table-tennis scene with a continuously stepped ball and persistent rackets, plus a minimal browser playback interface. This is an illustrative prototype, **not** a completed implementation of every advanced controller/arm requirement: see `TRIAL_REPORT.md` for scope, omissions and measured results.

## Run

Python 3.11+ with a working compiler/GL runtime:

```sh
python -m venv .venv
. .venv/bin/activate
pip install -e .
pingpong-demo
```
Open http://localhost:8000 and choose **Generate native playback**. This performs a finite offline run, writes `runs/latest/frame_*.jpg`, `animation.gif`, and `result.json`, then serves them for playback, pause, replay, scrub, and speed selection. Direct native export: `python -m pingpong_core.run`.

Docker Compose: `docker compose up --build`, then open http://localhost:8000. Generated run files are persisted in `./runs`.

## What to expect / limitations

Physics runs at 2 ms MuJoCo steps. Images used by perception are actual MuJoCo RGB renders. Each controller gets camera deliveries in its own observation lane with capture/delivery timestamps. The small stereo estimator fits a short window and deliberately returns zero spin (bearing-only observability is weak). Racket trajectories in this prototype are smooth bounded ready motion, not a solved rally. Arm geometry/IK functions are illustrative offline tools, not yet connected as animated arm meshes in the recorded frames. Contact outcomes are diagnostics only. No production timing, accurate return rate, hardware feasibility, or comprehensive specified-system behavior is claimed.
