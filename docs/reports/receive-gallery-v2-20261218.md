# More varied receive scenarios — 2026-12-18

The default gallery now has twelve families instead of eight: standard drive,
fast low drive, high arc, two wide crosscourt directions, high descending, strong
topspin, strong sidespin, short backspin, deep drive, and two wide lanes.
Forward-speed centers span 3.1–5.1 m/s, height centers 0.30–1.15 m, and lateral
velocity centers −1.5..+1.5 m/s. Spin includes backspin and substantially stronger
topspin/sidespin.

Every case draws launch X over 160 mm, lateral position ±80 mm, height ±35 mm,
forward speed ±7%, lateral velocity ±0.16 m/s, vertical velocity ±0.12 m/s,
and spin scale 0.7–1.3 plus independent ±10 rad/s axis perturbations. All draws
are deterministic from seed/case. Next increments case by two, keeping direction,
and cycles through twelve families before returning with fresh random variation.
Opposite directions in v2 rotate position, velocity and axial spin by 180 degrees
about Z. The family menu now lists all twelve families.

Generation remains a single bounded draw. It never asks the world or controller
whether to accept a shot, and never resamples for a hit or target success. Static
family ranges were checked for incoming table contacts, independently of control.
No world/contact/aerodynamic/solver/scheduling changes were made. Faster or wider
shots may expose the receive prototype’s existing capture/deadline limitations.

The original gallery and its exact random draw order remain available through
`launch_set=receive_v1`, shown as Legacy table receives (replay). Capture, native
execution and flight metadata use one shared selection function. Curated case-20
fixtures explicitly select v1; their bearings, timestamps, commands and physical
quality assertions are unchanged. Old external recordings that exported `auto`
require an explicit `receive_v1` setting for replay. New flight metadata exports
`gallery_version` so the launch definition is identifiable. Stress and fixed-hit
launches are unchanged.

Validation: 288 predictor checks across four seeds, three family cycles and
both directions reached the intended half, spanning 0.980 m in depth and
1.152 m in width. A separate 48-shot native no-racket audit across four
seed/cycle combinations and both directions found a first bounce on the intended
half in every sample and no earlier net contact; native spans were 0.935 m in
depth and 1.129 m in width. After the deep-drive range changed, its four audit
cases were reevaluated; 44 unchanged cases were reused. Raw native evidence is
in `reports/receive-gallery-v2-native-final.json`. These samples do not prove
all possible random seeds succeed.

Final integration suite: **115 passed, 4 skipped in 261.84 s**
(`reports/receive-gallery-v2-final-tests.log`), covering gallery diversity/native
contact, sparse correction, bounce receive, closed-loop demo, Lab, virtual time,
return timing and timing demo. The original depth-diversity check failed before
the deep-drive range was broadened; its threshold was retained and the complete
focused suite rerun against final source. Final wheel/runtime/UI byte agreement,
JavaScript syntax, pip check and diff check passed. No fresh RGB rendering,
browser animation, Docker run, or broad return-success claim is made here.
