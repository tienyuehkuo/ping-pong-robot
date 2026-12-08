# Demo catalog

Run commands from the repository root. **Closed-loop physical return is the recommended entrypoint.** All ports bind to localhost. Recipes live in `docker/`; root commands remain compatibility entrypoints (Docker Compose v2.20+). Do not run both port-8770 comparisons at once.

| Demo | Root Compose file | URL | Purpose / guide |
| --- | --- | --- | --- |
| **Closed-loop return** | `compose.closed-loop.yaml` | http://localhost:8776 | [Camera → physical racket → outgoing RGB](closed-loop.md) |
| Timing diagnostic | `compose.timing.yaml` | http://localhost:8775 | [Latency and queues; not physical return](timing.md) |
| RGB observations | `compose.rgb.yaml` | http://localhost:8774 | [Images → bearings → estimate](rgb.md) |
| Two-camera bearings | `compose.multiview.yaml` | http://localhost:8773 | [Ideal calibrated-bearing baseline](multiview.md) |
| Monocular flight | `compose.bearing-flight.yaml` | http://localhost:8772 | [Separate single-camera baseline](../bearing-flight-demo.md) |
| Interception comparison | `compose.interception-comparison.yaml` | http://localhost:8770 | [Two solvers, full native interaction](../interception-comparison.md) |
| Saved flight comparison | `compose.solver-flight.yaml` | http://localhost:8770 | [Saved pure-flight benchmark playback](../solver-flight-demo.md) |
| Calibrated contact | `compose.calibrated.yaml` | http://localhost:8768 | [Baseline vs calibrated contact](../calibrated-demo.md) |

Launch any catalog entry with `docker compose -f <file> up --build`. Maintained configurations can also be launched directly, e.g. `docker compose -f docker/compose/compose.closed-loop.yaml up --build`. The default `Dockerfile` preserves the original playground/server image; it is not the recommended closed-loop image.

Other module-based historical viewers: [original demo](../demo.md), [playground](../playground.md), [contact animation](../contact-demo.md), [contact comparison](../contact-comparison.md), [inverse-contact interaction](../inverse-contact-demo.md), [inverse replay](../inverse-replay.md), [solver comparison](../solver-comparison.md), and [incoming interception](../interception-demo.md).

Browser checks live in `tools/validation/`; see [repository layout](../repository-layout.md#verification).
