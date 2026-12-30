"""Independent MuJoCo execution; only the initial ball state is assigned."""

import math
import numpy as np
from ping_pong_sim.physics.ball_physics import (
    MASS,
    INERTIA,
    RADIUS,
    TIMESTEP,
    CONTACT_SOLIMP,
    Aerodynamics,
)
from ping_pong_sim.simulation.contact_material import STIFFNESS, DAMPING
from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z, RACKET_HALF_THICKNESS

TABLE_XML = """<geom name="table" type="box" pos="0 0 .74" size="1.37 .7625 .02" rgba=".08 .32 .34 1"/>
<geom name="net" type="box" pos="0 0 .83625" size=".005 .9 .07625" rgba=".85 .85 .9 .6"/>
<geom name="floor" type="plane" size="5 5 .1" rgba=".16 .20 .24 1"/>"""


def execute(
    initial,
    contact_position,
    surface,
    lead,
    follow,
    *,
    reaction_delay=0.03,
    dt=TIMESTEP,
    sample_hz=180,
    aerodynamic_model=None,
):
    """Contact is scheduled at elapsed lead; returned times are relative to it.

    The ideal prescribed racket is parked until reaction_delay, then follows
    its backward-planned constant-velocity approach. Placement is unconstrained,
    not robot-arm motion or measured computation latency.
    """
    import mujoco as m

    if not all(math.isfinite(x) and x > 0 for x in (lead, follow, dt, sample_hz)):
        raise ValueError('lead, follow, dt, sample_hz must be positive and finite')
    if not math.isfinite(reaction_delay) or not 0 <= reaction_delay < lead:
        raise ValueError('reaction_delay must be nonnegative and less than lead')
    p = np.asarray(contact_position, dtype=float)
    if p.shape != (3,) or not np.isfinite(p).all():
        raise ValueError('contact_position must be a finite 3-vector')
    n = np.asarray(surface.normal)
    u = np.asarray(surface.point_velocity)
    quat = _quat_from_z(n)
    anchor = p - (RADIUS + RACKET_HALF_THICKNESS) * n
    aero = Aerodynamics() if aerodynamic_model is None else aerodynamic_model
    xml = f'''<mujoco><option timestep="{dt}" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic"/>
    <worldbody>{TABLE_XML}
    <body name="racket"><freejoint/><inertial pos="0 0 0" mass="1000000" diaginertia="1000000 1000000 1000000"/>
    <geom name="racket_geom" type="cylinder" size=".12 .008" contype="2" conaffinity="0"/></body>
    <body name="ball"><freejoint/><inertial pos="0 0 0" mass="{MASS}" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/>
    <geom name="ball_geom" type="sphere" size="{RADIUS}" contype="0" conaffinity="3"/></body></worldbody>
    <contact>'''
    for other in ('racket_geom', 'table', 'net', 'floor'):
        xml += f'<pair geom1="ball_geom" geom2="{other}" condim="3" friction=".3 .3 0 0 0" solref="{-STIFFNESS} {-DAMPING}" solimp="{CONTACT_SOLIMP}"/>'
    xml += '</contact></mujoco>'
    model = m.MjModel.from_xml_string(xml)
    data = m.MjData(model)
    ball = model.body('ball').id
    racket = model.body('racket').id
    bq = model.jnt_qposadr[model.body_jntadr[ball]]
    bv = model.jnt_dofadr[model.body_jntadr[ball]]
    rq = model.jnt_qposadr[model.body_jntadr[racket]]
    rv = model.jnt_dofadr[model.body_jntadr[racket]]
    data.qpos[bq : bq + 3] = initial.position
    data.qpos[bq + 3 : bq + 7] = [1, 0, 0, 0]
    data.qvel[bv : bv + 3] = initial.velocity
    data.qvel[bv + 3 : bv + 6] = initial.spin
    names = (
        'times',
        'positions',
        'velocities',
        'spins',
        'quaternions',
        'racket_positions',
        'racket_quaternions',
        'contact',
    )
    samples = {key: [] for key in names}
    count = 0
    onset = None
    outgoing = None
    incoming = None
    environment = []
    active_pairs = set()
    was_touch = False
    geom_ball = model.geom('ball_geom').id
    geom_racket = model.geom('racket_geom').id
    total = math.ceil((lead + follow) / dt)
    stride = max(1, round(1 / (sample_hz * dt)))
    for k in range(total + 1):
        elapsed = k * dt
        t = elapsed - lead
        active = elapsed >= reaction_delay
        data.qpos[rq : rq + 3] = anchor + u * t if active else np.array([0.0, 0.0, -10.0])
        data.qpos[rq + 3 : rq + 7] = quat
        data.qvel[rv : rv + 3] = u if active else 0.0
        data.qvel[rv + 3 : rv + 6] = 0.0
        m.mj_forward(model, data)
        vel = np.zeros(6)
        m.mj_objectVelocity(model, data, m.mjtObj.mjOBJ_BODY, ball, vel, 0)
        pairs = set()
        for j in range(data.ncon):
            c = data.contact[j]
            ids = {int(c.geom1), int(c.geom2)}
            if geom_ball not in ids:
                continue
            other = next(i for i in ids if i != geom_ball)
            pairs.add(other)
            if other != geom_racket and other not in active_pairs:
                environment.append(
                    dict(
                        time=t,
                        object=m.mj_id2name(model, m.mjtObj.mjOBJ_GEOM, other),
                        position=data.qpos[bq : bq + 3].tolist(),
                    )
                )
        touching = geom_racket in pairs
        if touching and not was_touch:
            count += 1
            if onset is None:
                onset = t
                incoming = dict(
                    position=data.qpos[bq : bq + 3].copy(),
                    velocity=vel[3:].copy(),
                    spin=vel[:3].copy(),
                )
        if onset is not None and was_touch and not touching and outgoing is None:
            outgoing = dict(
                time=t,
                position=data.qpos[bq : bq + 3].copy(),
                velocity=vel[3:].copy(),
                spin=vel[:3].copy(),
            )
        if k % stride == 0 or k == total:
            vals = (
                t,
                data.qpos[bq : bq + 3].copy(),
                vel[3:].copy(),
                vel[:3].copy(),
                data.qpos[bq + 3 : bq + 7].copy(),
                data.qpos[rq : rq + 3].copy(),
                quat.copy(),
                touching,
            )
            for key, value in zip(names, vals):
                samples[key].append(value)
        if k == total:
            break
        force, torque = aero.wrench(vel[3:], vel[:3])
        data.xfrc_applied[ball, :3] = force
        data.xfrc_applied[ball, 3:] = torque
        m.mj_step(model, data)
        was_touch = touching
        active_pairs = pairs
    result = {key: np.asarray(value) for key, value in samples.items()}
    result.update(
        contact_count=count,
        contact_time=onset,
        incoming=incoming,
        outgoing=outgoing,
        environment_contacts=environment,
        measured_outgoing_velocity=None if outgoing is None else outgoing['velocity'],
        measured_outgoing_spin=None if outgoing is None else outgoing['spin'],
        metadata=dict(
            timestep=dt,
            gravity=[0, 0, -9.81],
            aerodynamics='shared provisional Aerodynamics; world-frame applied wrench',
            execution='Only initial ball state assigned; MuJoCo generates impact and subsequent flight',
            racket='ideal prescribed translating disk; parked until reaction delay; no arm feasibility',
        ),
    )
    return result
