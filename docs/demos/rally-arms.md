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
(+2.22, 0, 0.12) and (-2.22, 0, 0.12) m in table coordinates.

## Kinematic and physics scope

The six joint origins, axes, and ranges follow the ROS-Industrial URDF. IK uses
bounded numerical least-squares continuation from the preceding sample. A
requested racket pose outside the candidate's reachable workspace or orientation
capability is reported as unreachable; the racket path, ball, and rally physics
are not changed to fit the robot. The per-frame joint values and pose residuals
are exported with the rally recording.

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
The focused offline arm suite passes (10 passed, 1 native-render test skipped). A native frame-render test is available
with `TEST_NATIVE_RENDER=1`; it could not be run in this environment because the
MuJoCo OSMesa/OpenGL binding fails to initialize (`OpenGL.platform.PLATFORM` has
no `GL` handle). A rendered appearance and full browser playback therefore
remain unverified here. Docker build/run is also unverified.
