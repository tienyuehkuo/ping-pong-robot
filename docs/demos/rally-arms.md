# FANUC LR Mate 200iD trial in rally playback

The rally viewer at `/lab/rally/` has an offline kinematic **trial candidate** for
FANUC LR Mate 200iD geometry. The robot shown is sourced from ROS-Industrial's
`fanuc_lrmate200id_support` package at revision
`d8f42bd73584b255df87098395512538882caea1`. See
`src/ping_pong_sim/data/models/fanuc_lrmate200id/PROVENANCE.txt` and `LICENSE`.
This is not confirmation that a pictured or physical robot is an LR Mate 200iD.
The 7 visual meshes are imported at URDF scale and mounted to poses computed from
the URDF joint chain. A trial 100 mm flange-to-racket-centre adapter is used;
that adapter is not a manufacturer end-effector. The arm bases remain at
(+2.22, 0, 0.12) and (-2.22, 0, 0.12) m in table coordinates. Each
base is rotated so the manufacturer neutral +X direction faces the table.

## Kinematic and physics scope

The six joint origins, axes, and ranges follow the ROS-Industrial URDF. IK uses
bounded numerical least-squares continuation from the preceding sample. A
requested racket pose that the bounded local solver cannot match is flagged
`unreachable`; this is a pose-fit failure, not proof of global infeasibility. The
racket path, ball, and rally physics are not changed to fit the robot. Failed
fits visibly separate the actual arm endpoint from the prescribed racket. The per-frame joint values and pose residuals
are exported with the rally recording. Joint position and speed bounds come from
the sourced URDF; acceleration warning thresholds are illustrative. Joints within
0.5 degrees of a bound are flagged. Wrist-axis alignment near joint 5 = 0 triggers
a singularity warning; this is not a complete Jacobian rank or safety check.

These arms are offline render-only followers added after the controller run.
They are not actuated MuJoCo bodies, are absent from controller RGB, and cannot
affect contacts. Meshes are visual-only and do not participate in collision
checks. The robot does not feed back into racket planning. This trial makes no
claims about actuator/speed feasibility, collision safety, exact physical robot
identity, or hardware performance. Numerical continuity and all camera-driven
rally outcomes must be reported from a specific run, not inferred from model
identity.

## Verification status

The sourced model XML with all 14 mesh assets (two arms) compiles in MuJoCo.
Native arm rendering tests pass with `TEST_NATIVE_RENDER=1` and OSMesa. On this
host, the missing OSMesa package was downloaded and extracted into an ignored
verification directory; no system configuration was changed. A wheel build also
succeeded and includes all seven meshes plus license and provenance.

A saved six-second camera-driven rally was checked at all 361 recorded poses,
using the unchanged base positions and the trial adapter. Side +1 had 77 pose-fit
failures and a maximum position residual of 0.287 m; side -1 had 278 failures and
a maximum residual of 0.239 m. Joint-bound warnings occurred in 40 and 240
samples respectively. These are results for one saved recording and this local
IK follower, not a workspace proof or a freshly generated rally. The trial is
not a drop-in kinematic fit for the existing prescribed racket paths.

The broader native arm/rally suite passed 23 tests, including a freshly generated
camera-driven rally and its native playback frames. The final focused arm suite
passed 15 tests after the deterministic joint-bound fixture was added. These
execution checks do not establish successful kinematic tracking or actuator
feasibility. Full browser playback and Docker build/run remain unverified.
