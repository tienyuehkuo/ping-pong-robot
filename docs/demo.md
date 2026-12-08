# Dockerized Random Ball Launcher Demo

Run a live, browser-based MuJoCo simulation in Docker (CPU-only OSMesa—no GPU or X11 forwarding required on macOS, Linux, or Windows).

## Run on your computer

From the repository root:

```sh
docker build -f docker/Dockerfile -t ping-pong-demo .
docker run --rm -p 8080:8080 ping-pong-demo
```

Then open **http://localhost:8080** in your browser.

### Optional flags

```sh
# Launch from the right side or alternate sides
docker run --rm -p 8080:8080 ping-pong-demo --launch-side alternate

# Start on the side view camera or use a different random seed
docker run --rm -p 8080:8080 ping-pong-demo --camera side_view --seed 42
```

### Browser controls

- **Launch New Ball** — immediately fire a new randomized ball.
- **Pause / Resume** — freeze or resume physics.
- **1.0x Speed / 0.5x Slow-Mo** — slow down to inspect bounces and spin curves.
- **Cameras** — switch between `Overview`, `Side View`, `Left Robot`, and `Right Robot`.

## Running the offline benchmark harness instead

The original `playground.py` CLI is still in the image:

```sh
docker run --rm --entrypoint ping-pong-playground -v "$PWD/results:/app/results" ping-pong-demo --render --output /app/results/run
```

## Notes & limitations

- Uses a **4 kHz** demo timestep (`0.25 ms`) with `solref=(-1e6, -100)` so live CPU rendering stays responsive. This is a visual demo mode, not the 64 kHz offline physics-audit baseline in `ball_physics.py`.
- The `docker/Dockerfile` recipe has not been built on the development container (which lacks Docker), though `ping_pong_sim.demos.demo_server` and its HTTP/OSMesa rendering path pass local tests (`tests/test_demo_server.py`).
