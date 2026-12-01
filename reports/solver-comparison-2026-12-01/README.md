# Side-by-side comparison evidence

Native comparison tests: 11 passed (native-tests.txt).
Browser acceptance: passed (browser-check.txt, browser-results.json).
121 paired frames; 56 distinct frame advances across 109 draws in the measured interval. Both panel images changed, pause held, replay and side/top cameras worked, same-shot reweighting preserved original state/target, arbitrary mode worked, and no JavaScript page errors occurred.

paired.png and before.png were captured in the real Chromium/native-MuJoCo playback; paired.png was visually inspected. This is local browser evidence, not proof of remote viewer delivery.

Full regression output: full-tests.txt.

See docs/solver-comparison.md for assumptions, budgets and reproduction. No equal-compute advantage or general accuracy improvement is claimed.
