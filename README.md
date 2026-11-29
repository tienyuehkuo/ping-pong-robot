# Ping-Pong Robot

A planning-first project for two identical simulated robot arms playing table tennis using camera observations, physical models, inverse planning, and constrained motion control.

## Status

This is a **documentation-only baseline**, established on 2026-11-29. The earlier experimental implementation is not the foundation of this plan. It remains recoverable in Git history and historical branches; no history is rewritten. No simulator, language, or GUI framework has been selected, and no implementation or performance results are claimed here.

## Goal

Demonstrate two robots rallying in simulated reality, each observing the ball through one unmarked-ball monocular RGB camera stream and controlling a physically constrained arm. Each return attempts a randomly requested target ball state, subject to feasibility and table-tennis rules.

The development horizon specified by the project owner is three weeks. The complete goal is ambitious and unverified; scope reductions must be explicit decisions, not silent substitutions.

## Read the plan

- [Project vision and requirements](docs/requirements.md): confirmed owner requirements, scientific limitations, and unresolved decisions.
- [Dependency-driven engineering plan](docs/engineering-plan.md): what to build first, prerequisite gates, experiments, and proof artifacts.

## Hard constraints

- CPU only, including any learning and camera-image rendering.
- Real-time operation; Dockerized environment; primarily Linux/macOS development.
- Intended compute demand no greater than a typical modern smartphone; a reference device and measurable budget are still to be selected.
- Desktop-first cross-platform design; Android is not required.
- No physical robot available. Future real-robot use informs interfaces; ROS 2 integration is not a current demo deliverable.

Success requires measured evidence, not just an animation. See the plan for verification gates and the distinction between numerical verification and physical validation.
