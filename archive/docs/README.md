# Documentation

## Start here

**The goal:** a table-tennis controller intended for a real robot, proved in simulation without using information taken directly from the simulator. Read [the goal and what counts as cheating](architecture/requirements.md#the-goal).

`docker compose up --build` launches the [current project demo](demos/minimal-rally.md) at http://localhost:8776: a generate button, viewport, Play/Pause button and time slider.

- [Deprecated unified experiment application](demos/lab.md): retained for historical and regression/research use; available through an explicit launcher rather than the minimal default.
- [Experiment and historical viewer index](demos/README.md)
- [Repository architecture and canonical paths](architecture/repository-layout.md)
- [Function design and readability](architecture/function-design.md)
- [Project-wide readability maintenance](architecture/readability-maintenance.md)
- [Cleanup verification and migration notes](architecture/cleanup-validation.md)
- [Requirements](architecture/requirements.md) and [engineering plan](architecture/engineering-plan.md): goals, not completion claims.

## Pipeline

1. [RGB observations and camera calibration](reference/rgb-bearing-pipeline.md)
2. [Asynchronous two-camera flight estimation](reference/multiview-bearing.md); [separate monocular estimator](reference/bearing-flight-estimator.md)
3. [Table-hit detection and validation](reference/table-hit-detection-validation.md)
4. [Direct racket-to-target search](reference/direct-contact.md), [forward flight](reference/forward-flight.md), and [surface contact](reference/surface-contact.md)
5. [Contact calibration protocol](reference/contact-calibration-protocol.md) and [frozen contact comparison](research/calibrated-comparison-demo.md)

## Robot mechanism exploration

- [Ten arm designs and interactive movement gallery](demos/arms.md): synchronized native kinematic animations, all ten topologies, dimensions and limitations.

- [Arm requirements and initial mechanism comparison](research/arm-design-exploration.md): measured pilot demands, Cartesian/serial/parallel shortlist, and proposed execution gates.

## Research and history

- [Research index](research-index.md): studies, older solver alternatives and retained evidence.
- [Historical project overview](research/project-overview.md): previous README preserved with dated claims explicitly historical.
- `reports/` and `audits/` under this directory are retained curated evidence. Top-level ignored `reports/` and `results/` are generated local runs. Neither is controller runtime input.
