# Closed-loop HTTP lifecycle repair — 2026-12-08

Joseph confirmed the Mac image built (including its native tests) and the
container server started. Subsequent /generate response writes raised
BrokenPipeError, followed by a second failure while attempting to send a 500.
This proves the client connection was gone at response time, not why it closed
or that the ball simulation failed. Browser navigation/reload is one possible
cause; the supplied log alone does not establish the trigger. Orphan-container
warnings are separate from the socket traceback and do not require deleting
other demos.

## Changes

- Shared response writer handles broken pipe, connection reset and connection
  abort at either header or body write, closes that connection and does not
  retry with an error response over the dead socket. Other generation errors
  still return 400/500; the fix is not a blanket exception suppression.
- Closed-loop generation coalesces only overlapping identical requests using
  a shared Future. Native generation remains serialized. Later explicit
  generation remains fresh, including new measured controller runtimes.
- Asset publication remains atomic; expensive generation no longer holds its
  asset lock throughout computation. A failed generation releases its pending
  entry and propagates the failure to waiters; subsequent retries are allowed.
- Tests cover reset/broken-pipe/abort at headers/body for 200/400/500 responses,
  a real TCP reset during generation followed by a successful overlapping
  reload, health response recovery, duplicate-work prevention and failure retry.
  New HTTP regressions are included in Dockerfile.closed-loop.

## Verification

Docker-selected tests against a freshly built installed wheel outside the
checkout with native OSMesa: **79 passed in 181.96 s**, exit 0. Quick HTTP/RGB/
timing tests: **33 passed, 2 native-opt-in tests skipped in 1.83 s**; those native
paths are exercised in the selected native run where included. Actual repaired-image
Docker execution remains unavailable on the development host. The user’s
successful earlier build/start does not prove the new repair runs in Docker.
