# Baseline vs calibrated: local Docker demo

Requires Docker Engine/Desktop with Docker Compose v2. Run the commands below
from the repository root (the directory containing docker/compose/compose.calibrated.yaml).

## Start

docker compose -f docker/compose/compose.calibrated.yaml up --build

Open http://localhost:8768 in your browser. First build downloads the base image,
Debian libraries and Python packages; internet access is required for building.
First page/camera load renders151native paired frames on CPU and may take a
minute or longer. Wait for the Ready message. Later replay uses buffered frames.
No Python installation, GPU, host display server, training data, or OpenClaw is
needed on your computer. The fitted parameter JSON is included in the image.

## What you see
LEFT baseline original contact model, RIGHT frozen36-shot calibrated model.
Both use the same direct planner, incoming ball, full target, evaluation budget
and independently stepped MuJoCo world. Both plans finish before either world
execution; neither sees actual outcomes while planning. Net/flight/world unchanged.

Default shot0:first table landing error11.7cm baseline vs1.7cm calibrated in the
verified local run (small numerical/platform variations possible). Other shot
indices0–323 include failures and conditions where calibration may not improve.
Pause,Replay,Scrub,rate and shared camera controls;New shot or explicit index;
edit target-preference scales then Re-solve same shot. Green dashed paths are
predictions;cyan/orange paths are actual native-world trajectories. Full paths
stay visible while paused. Landing error is distinct from position error at the
original requested time. Not a real hardware/real-time demonstration.

## Stop

docker compose -f docker/compose/compose.calibrated.yaml down

## Alternative Docker commands (no Compose)

docker build -f docker/Dockerfile.calibrated -t ping-pong-calibrated .
docker run --rm --init -p 127.0.0.1:8768:8080 ping-pong-calibrated

If8768 is occupied,change the host-side port in docker/compose/compose.calibrated.yaml, e.g.
127.0.0.1:8769:8080,and open http://localhost:8769. Binding defaults to loopback,
not your LAN. No host directory/socket mounts or privileged mode are required.

## Packaging and verification
Native rendering inside the image uses Mesa OSMesa software rendering, not
Xvfb, EGL, a host X socket, or NVIDIA runtime. Docker build runs20model/demo tests,
including actual native-render and plan-before-world checks, before producing
the image. Frozen law: e=.8584291775,beta=.2564276027,mu=.8;mu is not uniquely
identified by the calibration data and is not a measured material coefficient.

The application was verified locally with19new/existing-demo tests including
native rendering, and browser tests of both-pane frame progression,pause,scrub,
replay,synchronization,one physical contact per world and zero page errors.
IMPORTANT: Docker/Podman is not installed in the development execution host,
so the actual image build/container execution could not be tested there. The
container recipes and context were checked;build-time tests are mandatory and
will fail the build rather than hide a rendering or dependency error.

The frozen model is package data at src/ping_pong_sim/data/calibrated-contact.json.
The installed application does not import scripts from the repository root and
needs no generated reports to run. See [repository layout](repository-layout.md)
for experiment commands, curated evidence and ignored local outputs.
