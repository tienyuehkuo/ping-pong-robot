# Demo catalog

The current project demo is the active application launched by Compose. The old Ping-Pong Lab is deprecated and preserved.

`docker compose up --build` opens the [current project demo](minimal-rally.md) at http://localhost:8776: **Generate random demo**, a live generation progress bar, a viewport, a **Play/Pause** button and a time slider, with automatic native playback and two synchronized controller-processing timelines below the playback controls.

## Gazebo prototype

[Gazebo Jetty in Docker](gazebo.md): opt-in camera-driven single-return
integration for Apple Silicon and AMD64 hosts. Launch with
`docker compose --profile gazebo up --build gazebo` and open http://localhost:8778
for launch/reset, the native desktop, camera feeds and measured/predicted
diagnostics. Physical return reliability and real-time speed are unverified; the FANUC trial arm uses Gazebo joint actuators and measured joint-state feedback, with approximate simulation dynamics.

## Deprecated lab

Retained [Ping-Pong Lab](lab.md): stop the default demo to free port 8776, then launch the lab explicitly:

```sh
docker compose build
docker compose run --rm --service-ports --entrypoint ping-pong-lab ping-pong-app --host 0.0.0.0 --port 8080
```

Open http://localhost:8776 and select physical camera return, RGB estimation, timing diagnostic, table contact, or historical simultaneous solver comparison in the common navigation.

## Component references

- [Physical return](closed-loop.md)
- [Simple two-sided rally prototype](rally.md)
- [Selected six-axis arms attached to rally rackets](rally-arms.md)
- [Ten ping-pong arm designs and movement animations](arms.md)
- [RGB observations](rgb.md)
- [Timing scope](timing.md)
- [Historical solver comparison](../research/interception-comparison.md)

## Archived standalone entrypoints

Standalone Dockerfiles and Compose files have been removed; Git history preserves them. Python modules remain for regression/research compatibility, not as additional supported application launchers. Do not launch separate component servers for the integrated workflow. Older studies not yet incorporated: [two-camera bearings](multiview.md), [monocular flight](../research/bearing-flight-demo.md), [saved pure-flight benchmark](../research/solver-flight-demo.md), [calibrated contact](../research/calibrated-demo.md), [original playground](../research/playground.md). These have different scopes, not interchangeable implementations of the same experiment.

Browser checks live in `tools/validation/`; see [verification](../architecture/repository-layout.md#verification).
