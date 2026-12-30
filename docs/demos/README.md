# Demo catalog

The current project demo is the active application launched by Compose. The old Ping-Pong Lab is deprecated and preserved.

`docker compose up --build` opens the [current project demo](minimal-rally.md) at http://localhost:8776: **Generate random demo**, a live generation progress bar, a viewport, a **Play/Pause** button and a time slider, with automatic native playback and two synchronized controller-processing timelines below the playback controls.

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
- [Stäubli TX60 arms holding the rally rackets](rally-arms.md)
- [Live view of a Gazebo rally](gazebo-live-view.md)
- [ROS 2 controller on its web console, following Gazebo serves and planning the racket's way](ros2-ball-observer.md)
- [Ten ping-pong arm designs and movement animations](arms.md)
- [RGB observations](rgb.md)
- [Timing scope](timing.md)
- [Historical solver comparison](../research/interception-comparison.md)

## Archived standalone entrypoints

Standalone Dockerfiles and Compose files have been removed; Git history preserves them. Python modules remain for regression/research compatibility, not as additional supported application launchers. Do not launch separate component servers for the integrated workflow. Older studies not yet incorporated: [two-camera bearings](multiview.md), [monocular flight](../research/bearing-flight-demo.md), [saved pure-flight benchmark](../research/solver-flight-demo.md), [calibrated contact](../research/calibrated-demo.md), [original playground](../research/playground.md). These have different scopes, not interchangeable implementations of the same experiment.

Browser checks live in `tools/validation/`; see [verification](../architecture/repository-layout.md#verification).
