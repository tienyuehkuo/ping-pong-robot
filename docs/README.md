# Documentation

## Start here

- [Recommended physical-return demo](demos/closed-loop.md)
- [Demo catalog](demos/README.md): choose a viewer by purpose, not by newest filename.
- [Repository architecture and compatibility policy](repository-layout.md)
- [Cleanup verification and compatibility limits](cleanup-validation.md)
- [Requirements](requirements.md) and [engineering plan](engineering-plan.md): goals, not completion claims.

## Pipeline

1. [RGB observations and camera calibration](rgb-bearing-pipeline.md)
2. [Asynchronous two-camera flight estimation](multiview-bearing.md); [separate monocular estimator](bearing-flight-estimator.md)
3. [Table-hit detection and validation](table-hit-detection-validation.md)
4. [Direct racket-to-target search](direct-contact.md), [forward flight](forward-flight.md), and [surface contact](surface-contact.md)
5. [Contact calibration protocol](contact-calibration-protocol.md) and [frozen contact comparison](calibrated-comparison-demo.md)

## Research and history

- [Research index](research-index.md): studies, older solver alternatives and retained evidence.
- [Historical project overview](project-overview.md): previous README preserved with dated claims explicitly historical.
- `reports/` and `audits/` under this directory are retained curated evidence. Top-level ignored `reports/` and `results/` are generated local runs. Neither is controller runtime input.
