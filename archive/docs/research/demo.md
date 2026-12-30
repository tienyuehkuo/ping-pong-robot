# Historical random-ball launcher

> Historical standalone study: its dedicated Docker packaging was removed. Use [Ping-Pong Lab](../demos/lab.md) for the supported application; this study remains available through native Python with project dependencies and a working MuJoCo graphics backend.

## Native research launch

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 python -m ping_pong_sim.demos.demo_server --port 8080
```

Open http://localhost:8080. Optional CLI flags include `--launch-side alternate`, `--camera side_view` and `--seed 42`.

### Browser controls

- **Launch New Ball** — immediately fire a new randomized ball.
- **Pause / Resume** — freeze or resume physics.
- **1.0x Speed / 0.5x Slow-Mo** — slow down to inspect bounces and spin curves.
- **Cameras** — switch between `Overview`, `Side View`, `Left Robot`, and `Right Robot`.

## Running the offline benchmark harness instead

Use the installed native offline CLI:

```sh
MUJOCO_GL=osmesa ping-pong-playground --render --output results/run
```

## Notes & limitations

- Production table contacts now use the shared versioned world profile, not a launcher-specific timestep/material override. This historical viewer is not an autonomous rally.
- Dedicated container packaging was removed. Native verification does not establish Docker execution.
