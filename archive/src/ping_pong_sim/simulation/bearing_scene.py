"""Native free-ball scene definition for independent bearing evaluation."""

from ping_pong_sim.physics.ball_physics import MASS, INERTIA, RADIUS

XML = f"""<mujoco><option timestep="0.0001" gravity="0 0 -9.81" integrator="implicitfast"/>
<visual><global offwidth="960" offheight="640"/><headlight ambient=".5 .5 .5" diffuse=".7 .7 .7"/></visual>
<asset><texture name="grid" type="2d" builtin="checker" width="128" height="128" rgb1=".12 .16 .20" rgb2=".18 .22 .26"/><material name="grid" texture="grid" texrepeat="10 10"/></asset>
<worldbody><light pos="0 0 6"/><geom type="plane" pos="0 0 -2" size="10 10 .01" material="grid" contype="0" conaffinity="0"/>
<body name="ball" pos="4 1 3"><freejoint/><inertial pos="0 0 0" mass="{MASS}" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/><geom name="ball" type="sphere" size="{RADIUS}" rgba="1 .4 .05 1"/></body>
</worldbody></mujoco>"""
