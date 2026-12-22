# Experiment application

**Use [Ping-Pong Lab](lab.md): one process, port and Compose launch.**

```sh
docker compose up --build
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
