"""Independent MuJoCo stepped ball/racket contact dynamics.

Gravity and aerodynamics are disabled so the supplied velocity/spin are the
free-flight state at nominal impact time zero. The racket is a finite high-mass
free-joint cylinder with pose and velocity prescribed each timestep; collision impulses are generated only by
MuJoCo's contact solver, never by a predictor.
"""

import math
import numpy as np

from ping_pong_sim.physics.ball_physics import MASS, INERTIA, RADIUS, TIMESTEP, CONTACT_SOLIMP
from ping_pong_sim.simulation.contact_material import STIFFNESS, DAMPING

CONTACT = np.array([0.0, 0.0, 1.2])
RACKET_RADIUS = 0.12
RACKET_HALF_THICKNESS = 0.008


def _unit(v, name):
    a = np.asarray(v, dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all() or np.linalg.norm(a) < 1e-12:
        raise ValueError(f'{name} must be a finite nonzero 3-vector')
    return a / np.linalg.norm(a)


def _quat_from_z(axis):
    """MuJoCo wxyz quaternion rotating local +Z to axis."""
    z = np.array([0.0, 0.0, 1.0])
    c = float(np.dot(z, axis))
    if c < -1 + 1e-12:
        return np.array([0.0, 1.0, 0.0, 0.0])
    q = np.r_[1 + c, np.cross(z, axis)]
    return q / np.linalg.norm(q)


def build_interaction(
    velocity, spin, normal, surface_velocity, *, lead=0.10, follow=0.18, dt=TIMESTEP, sample_hz=120
):
    """Step a finite translating racket/ball collision and return sampled states.

    ``normal`` points from the racket toward the ball (the outward face normal). ``velocity``
    and ``spin`` are world-frame states at nominal impact t=0. Returned times
    are relative to that instant. Racket translation is prescribed and constant.
    """
    v = np.asarray(velocity, dtype=float)
    w = np.asarray(spin, dtype=float)
    u = np.asarray(surface_velocity, dtype=float)
    n = _unit(normal, 'normal')
    if any(a.shape != (3,) or not np.isfinite(a).all() for a in (v, w, u)):
        raise ValueError('velocity, spin, surface_velocity must be finite 3-vectors')
    if not all(math.isfinite(x) and x > 0 for x in (lead, follow, dt, sample_hz)):
        raise ValueError('lead, follow, dt and sample_hz must be positive and finite')
    import mujoco

    quat = _quat_from_z(n)
    ball0 = CONTACT - v * lead
    center0 = CONTACT - (RADIUS + RACKET_HALF_THICKNESS) * n - u * lead
    xml = f'''<mujoco><option timestep="{dt}" gravity="0 0 0" integrator="implicitfast" cone="elliptic"/>
      <worldbody><body name="racket" pos="{center0[0]} {center0[1]} {center0[2]}" quat="{quat[0]} {quat[1]} {quat[2]} {quat[3]}"><freejoint/><inertial pos="0 0 0" mass="1000000" diaginertia="1000000 1000000 1000000"/>
        <geom name="racket_geom" type="cylinder" size="{RACKET_RADIUS} {RACKET_HALF_THICKNESS}" contype="1" conaffinity="1"/></body>
        <body name="ball"><freejoint/><inertial pos="0 0 0" mass="{MASS}" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/><geom name="ball_geom" type="sphere" size="{RADIUS}"/></body></worldbody>
      <contact><pair geom1="racket_geom" geom2="ball_geom" condim="3" friction=".3 .3 0 0 0" solref="{-STIFFNESS} {-DAMPING}" solimp="{CONTACT_SOLIMP}"/></contact></mujoco>'''
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    racket = model.body('racket').id
    ball = model.body('ball').id
    racket_qpos = model.jnt_qposadr[model.body_jntadr[racket]]
    racket_qvel = model.jnt_dofadr[model.body_jntadr[racket]]
    ball_qpos = model.jnt_qposadr[model.body_jntadr[ball]]
    ball_qvel = model.jnt_dofadr[model.body_jntadr[ball]]
    data.qpos[ball_qpos : ball_qpos + 3] = ball0
    data.qpos[ball_qpos + 3 : ball_qpos + 7] = [1, 0, 0, 0]
    data.qvel[ball_qvel : ball_qvel + 3] = v
    data.qvel[ball_qvel + 3 : ball_qvel + 6] = w
    mujoco.mj_forward(model, data)

    times, positions, velocities, spins, quaternions, racket_positions, racket_quats, contacts = (
        [] for _ in range(8)
    )
    count = 0
    was_contact = False
    impact_onset = None
    outgoing = None
    duration = lead + follow
    sample_step = max(1, round(1 / (sample_hz * dt)))
    total = math.ceil(duration / dt)
    for k in range(total + 1):
        t = -lead + k * dt
        data.qpos[racket_qpos : racket_qpos + 3] = (
            CONTACT - (RADIUS + RACKET_HALF_THICKNESS) * n + u * t
        )
        data.qpos[racket_qpos + 3 : racket_qpos + 7] = quat
        data.qvel[racket_qvel : racket_qvel + 3] = u
        data.qvel[racket_qvel + 3 : racket_qvel + 6] = 0
        mujoco.mj_forward(model, data)
        touching = data.ncon > 0
        if touching and not was_contact:
            count += 1
            if impact_onset is None:
                impact_onset = t
        if impact_onset is not None and not touching and outgoing is None:
            vel6 = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, vel6, 0)
            outgoing = (vel6[3:].copy(), vel6[:3].copy())
        if k % sample_step == 0 or touching or k == total:
            vel6 = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, vel6, 0)
            times.append(t)
            positions.append(data.qpos[ball_qpos : ball_qpos + 3].copy())
            velocities.append(vel6[3:].copy())
            spins.append(vel6[:3].copy())
            quaternions.append(data.qpos[ball_qpos + 3 : ball_qpos + 7].copy())
            racket_positions.append(data.qpos[racket_qpos : racket_qpos + 3].copy())
            racket_quats.append(data.qpos[racket_qpos + 3 : racket_qpos + 7].copy())
            contacts.append(touching)
        if k == total:
            break
        mujoco.mj_step(model, data)
        was_contact = touching
    # Capture latest post-contact state if it has separated; otherwise leave unset.
    if outgoing is None and impact_onset is not None and data.ncon == 0:
        vel6 = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, vel6, 0)
        outgoing = (vel6[3:].copy(), vel6[:3].copy())
    return dict(
        times=np.asarray(times),
        positions=np.asarray(positions),
        velocities=np.asarray(velocities),
        spins=np.asarray(spins),
        quaternions=np.asarray(quaternions),
        racket_positions=np.asarray(racket_positions),
        racket_quaternions=np.asarray(racket_quats),
        contact=np.asarray(contacts, dtype=bool),
        contact_count=count,
        measured_outgoing_velocity=None if outgoing is None else outgoing[0],
        measured_outgoing_spin=None if outgoing is None else outgoing[1],
        contact_time=impact_onset,
        metadata=dict(
            xml=xml,
            timestep=dt,
            gravity=[0, 0, 0],
            stiffness=STIFFNESS,
            damping=DAMPING,
            restitution_reference=math.exp(
                -math.pi
                * (DAMPING / (2 * math.sqrt(STIFFNESS)))
                / math.sqrt(1 - (DAMPING / (2 * math.sqrt(STIFFNESS))) ** 2)
            ),
            friction=0.3,
            racket_radius=RACKET_RADIUS,
            racket_half_thickness=RACKET_HALF_THICKNESS,
            note='Provisional explicit MuJoCo contact law; finite free-joint racket pose and velocity are prescribed before each step; ball dynamics are never overwritten.',
        ),
    )
