# Edge-region receive and causal acquisition — 2026-12-18

## Reported failure

Uploaded v2 seed 20261207 / case 50 bounced correctly at 408.313 ms,
near X=0.786 m. The ball was about 0.257 m high at 600 ms. All 36 planning
callbacks rejected interception before calling the accepted return solver.
A fixed 750 ms acquisition horizon forced contact to 800 ms or later; early
predictions were already below the 80 mm height gate then. Camera confirmation
arrived at 658 ms, and the blanket 160 ms planning reserve pushed its earliest
contact beyond the useful height window. No stroke committed.

## Correction

Interception now prefers a spatial region from 250 mm inside to 350 mm beyond
the receiving end edge. The camera-derived post-bounce trajectory is sampled
every 5 ms; the feasible point closest to the end edge determines arrival/contact
time. Height, receiving-half, post-bounce and next-surface exclusions remain.
If the region has already passed, the closest feasible point on the remaining
trajectory is an explicitly labeled fallback. There is no fixed earliest hit
based on the acquisition horizon.

The concurrent planner reserves the last observed planning cost ×1.25 (minimum
10 ms, initial 40 ms ×1.25), configured command/reaction/extra-plan delays and
40 ms approach buffer. The serial baseline uses the same reported-cost rule.
This is an engineering reserve, not a latency guarantee: actual measured
completion/delivery still decides whether a command can execute.

The scheduler registers command/evidence availability and commitment events.
Once completed controller work commits a stroke, acquisition closes at that
cutoff. No-racket prerecorded frames captured at or after it are not acquired,
processed or exported. All frames captured earlier retain their original times
and drain even when delivered after commitment. Not-acquired frames are reported
separately from drops. A contradiction that cancels commitment leaves acquisition
open. No world state or actual contact outcome determines this boundary.

Finish-then-latest immutable solves and lossless earlier-frame history are
preserved. No mandatory camera confirmation was reintroduced. World physics,
net, return inverse solver and frozen racket calibration are unchanged.

## Verification and limits

The new case-50 fixture retains recorded RGB-derived bearings, capture times,
scenario settings and supplied launch metadata, without a world trajectory or
contact outcome. The original case-20 target-quality assertions are unchanged.
New tests cover speed-dependent edge arrival before 800 ms, both serial and
concurrent acquisition boundaries, delayed pre-cutoff frame drainage, canceled
commitment, and an independently stepped native return for case 50. Explicit
planning-reserve and next-surface tests were updated to exercise those policies
without depending on the removed 800 ms restriction; no target-quality threshold
was relaxed.

The audit supports production process-isolated scheduling using recorded
bearings (not freshly rendered/detected RGB):

```sh
python -m ping_pong_sim.experiments.receive_recording_audit recording.json --process-lanes --output results/edge-audit.json --trace-output results/edge-trace.json
```

The audit now also uses seed+case for delivery jitter, matching the demo.

One measured process replay committed at 585.628 ms, nominal contact 625.628 ms,
and physically contacted at 598.582 ms after the receiving-half table bounce.
There was zero activation overlap and maximum penetration 0.775 mm. Nine later
captures were not acquired. The original no-stroke failure is removed.
However, this run selected an old predicted rebound: outgoing speed was about
12.4 m/s and actual target error **1.615 m**, outside the requested 50 mm tolerance.
Its first corrected estimate completed at 655 ms, after commitment; two prior
estimate completions took roughly 90–160 ms under the observed load. Earlier
measured replays also made contact but missed by 1.21–1.24 m. These results are
not successful target returns. Latency-sensitive estimation/execution accuracy
remains unresolved and must not be hidden behind contact counts.

The separate functional replay with explicitly modeled 10 ms estimation / 40 ms
planning costs committed at 589.541 ms and physically contacted at 628.979 ms.
It used two sparse correction observations, had zero activation overlap and
0.528 mm maximum penetration, and missed the target by **59.609 mm**. This also
fails the requested 50 mm tolerance. Modeled costs do not establish measured
process latency or end-to-end RGB performance.

The final focused suite completed with **158 passed, 5 skipped in 245.58 s**.
The built wheel matched all seven changed runtime/UI files; JavaScript syntax,
package dependencies and diff whitespace checks passed. The full repository
suite was not rerun. No fresh RGB rendering, outgoing-camera
acceptance, browser playback/control or Docker execution was verified here.
