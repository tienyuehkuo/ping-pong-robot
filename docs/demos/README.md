# Demo catalog

Run commands from the repository root. **Closed-loop physical return is the recommended entrypoint.** All ports bind to localhost. Recipes live only in `docker/`; use the canonical paths below. There are no root wrappers or symlink aliases. Do not run both port-8770 comparisons at once.

| Demo | Compose file (from repository root) | URL | Purpose / guide |
| --- | --- | --- | --- |
| **Closed-loop return** | `docker/compose/compose.closed-loop.yaml` | http://localhost:8776 | [Camera → physical racket → outgoing RGB](closed-loop.md) |
| Timing diagnostic | `docker/compose/compose.timing.yaml` | http://localhost:8775 | [Latency and queues; not physical return](timing.md) |
| RGB observations | `docker/compose/compose.rgb.yaml` | http://localhost:8774 | [Images → bearings → estimate](rgb.md) |
| Two-camera bearings | `docker/compose/compose.multiview.yaml` | http://localhost:8773 | [Ideal calibrated-bearing baseline](multiview.md) |
| Monocular flight | `docker/compose/compose.bearing-flight.yaml` | http://localhost:8772 | [Separate single-camera baseline](../bearing-flight-demo.md) |
| Interception comparison | `docker/compose/compose.interception-comparison.yaml` | http://localhost:8770 | [Two solvers, full native interaction](../interception-comparison.md) |
| Saved flight comparison | `docker/compose/compose.solver-flight.yaml` | http://localhost:8770 | [Saved pure-flight benchmark playback](../solver-flight-demo.md) |
| Calibrated contact | `docker/compose/compose.calibrated.yaml` | http://localhost:8768 | [Baseline vs calibrated contact](../calibrated-demo.md) |

Launch any catalog entry with `docker compose -f <file> up --build`. For a direct image build, specify its canonical Dockerfile and repository-root context, e.g. `docker build -f docker/Dockerfile.closed-loop -t ping-pong-closed-loop .`. `docker/Dockerfile` is the original playground/server image; it is not the recommended closed-loop image.

Other module-based historical viewers: [original demo](../demo.md), [playground](../playground.md), [contact animation](../contact-demo.md), [contact comparison](../contact-comparison.md), [inverse-contact interaction](../inverse-contact-demo.md), [inverse replay](../inverse-replay.md), [solver comparison](../solver-comparison.md), and [incoming interception](../interception-demo.md).

Browser checks live in `tools/validation/`; see [repository layout](../repository-layout.md#verification).
