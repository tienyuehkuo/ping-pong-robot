# Historical baseline versus calibrated contact study

> Historical standalone study: its dedicated Docker packaging was removed. Use [Ping-Pong Lab](../demos/lab.md) for the supported application; this study remains available through native Python with project dependencies and a working MuJoCo graphics backend.

## Native research launch

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 python -m ping_pong_sim.demos.calibrated_comparison --port 8768 --seed 0
```

Open http://localhost:8768; Ctrl-C stops the server. Initial native paired-frame preparation can take a minute or longer. The frozen parameter JSON is bundled with the installed package.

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

## Packaging and verification

Frozen law: e=.8584291775, beta=.2564276027, mu=.8; mu is not uniquely identified by the calibration data and is not a measured material coefficient.

The application was verified locally with19new/existing-demo tests including
native rendering, and browser tests of both-pane frame progression,pause,scrub,
replay,synchronization,one physical contact per world and zero page errors.
The former standalone container recipe is recoverable in Git history, not maintained alongside the Lab. Native results do not verify container execution.

The frozen model is package data at src/ping_pong_sim/data/models/calibrated-contact.json.
The installed application does not import scripts from the repository root and
needs no generated reports to run. See [repository layout](../architecture/repository-layout.md)
for experiment commands, curated evidence and ignored local outputs.
