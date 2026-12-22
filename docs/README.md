# Documentation

## Start here

- [Unified experiment application](demos/lab.md)
- [Experiment and historical viewer index](demos/README.md)
- [Repository architecture and canonical paths](repository-layout.md)
- [Function design and readability](function-design.md)
- [Project-wide readability maintenance](readability-maintenance.md)
- [Cleanup verification and migration notes](cleanup-validation.md)
- [Requirements](requirements.md) and [engineering plan](engineering-plan.md): goals, not completion claims.

## Pipeline

1. [RGB observations and camera calibration](rgb-bearing-pipeline.md)
2. [Asynchronous two-camera flight estimation](multiview-bearing.md); [separate monocular estimator](bearing-flight-estimator.md)
3. [Table-hit detection and validation](table-hit-detection-validation.md)
4. [Direct racket-to-target search](direct-contact.md), [forward flight](forward-flight.md), and [surface contact](surface-contact.md)
5. [Contact calibration protocol](contact-calibration-protocol.md) and [frozen contact comparison](calibrated-comparison-demo.md)

## Robot mechanism exploration

- [Ten arm designs and interactive movement gallery](demos/arms.md): synchronized native kinematic animations, all ten topologies, dimensions and limitations.

- [Arm requirements and initial mechanism comparison](arm-design-exploration.md): measured pilot demands, Cartesian/serial/parallel shortlist, and proposed execution gates.

## Research and history

- [Research index](research-index.md): studies, older solver alternatives and retained evidence.
- [Historical project overview](project-overview.md): previous README preserved with dated claims explicitly historical.
- `reports/` and `audits/` under this directory are retained curated evidence. Top-level ignored `reports/` and `results/` are generated local runs. Neither is controller runtime input.
