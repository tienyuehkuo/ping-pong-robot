# Demo catalog

**Deprecated as of 2026-12-22.** The former default Ping-Pong Lab demo is retained for historical reference and regression/research use. It is no longer the recommended project demo. The default Compose launch now opens the minimal random rally demo. The lab remains available through its explicit launcher; its URLs and experiment implementations are unchanged; no demo code or saved results are removed.

`docker compose up --build` opens the [minimal random rally demo](minimal-rally.md) at http://localhost:8776: **Generate random demo**, a viewport, a **Play/Pause** button and a time slider, with automatic native playback.

Retained [Ping-Pong Lab](lab.md): stop the default demo to free port 8776, then launch the lab explicitly:

```sh
docker compose build
docker compose run --rm --service-ports --entrypoint ping-pong-lab ping-pong-lab --host 0.0.0.0 --port 8080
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
