"""Estimate-only target-based racket planning; independent continuous MuJoCo execution."""

from ping_pong_sim.control.return_policy import eligible_return_updates, stroke_state

import numpy as np
import mujoco as m
import math
from ping_pong_sim.scenarios.serves import launch, receive_gallery
from ping_pong_sim.simulation.table_scene import scene_xml
from ping_pong_sim.physics.ball_physics import RADIUS, TIMESTEP, Aerodynamics, CONTACT_SOLIMP
from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z
from ping_pong_sim.simulation.contact_material import STIFFNESS, DAMPING


def world_xml():
    racket = """<body name="racket" pos="0 0 -10"><freejoint/><inertial pos="0 0 0" mass="1000000" diaginertia="1000000 1000000 1000000"/><geom name="racket_geom" type="cylinder" size=".12 .008" rgba=".8 .12 .18 1" contype="0" conaffinity="0"/></body>"""
    pair = f'<pair geom1="ball" geom2="racket_geom" condim="3" friction=".3 .3 0 0 0" solref="{-STIFFNESS} {-DAMPING}" solimp="{CONTACT_SOLIMP}"/>'
    return (
        scene_xml()
        .replace('</worldbody>', racket + '</worldbody>')
        .replace('</contact>', pair + '</contact>')
    )


def execute_return(
    seed, case, updates, config, policy='aware', follow=0.65, *, contact_dt=TIMESTEP, estimates=None
):
    """Latest effective plan until fixed 40 ms pre-hit commit, then one stroke.

    Unconstrained prescribed racket positioning at activation is explicit; after
    commitment it translates continuously through the predicted contact point.
    No ball assignment except its launch. No truth feedback into selection/motion.
    """
    if not math.isfinite(contact_dt) or not 0 < contact_dt <= TIMESTEP:
        raise ValueError('contact_dt must be positive and no larger than accepted contact TIMESTEP')
    xml = world_xml()
    model = m.MjModel.from_xml_string(xml)
    data = m.MjData(model)
    ball = model.body('ball').id
    racket = model.body('racket').id
    bq = model.jnt_qposadr[model.body_jntadr[ball]]
    bv = model.jnt_dofadr[model.body_jntadr[ball]]
    rq = model.jnt_qposadr[model.body_jntadr[racket]]
    rv = model.jnt_dofadr[model.body_jntadr[racket]]
    p, v, w = launch(seed, case, receive=receive_gallery(config))
    data.qpos[bq : bq + 3] = p
    data.qvel[bv : bv + 3] = v
    data.qvel[bv + 3 : bv + 6] = w
    data.qpos[rq : rq + 3] = [0, 0, -10]
    hit_time = config.hit_time_s
    receive_reason = None
    if config.receive_after_bounce:
        from ping_pong_sim.control.bounce_receive import select_receive_commit

        chosen, cutoff, receive_reason = select_receive_commit(
            updates, estimates or [], config, policy
        )
        if chosen is not None:
            hit_time = chosen['result']['return_plan']['deadline_s']
        else:
            cutoff = config.hit_time_s - 0.04
    else:
        cutoff = max(0.31, config.hit_time_s - 0.04)
        candidates = eligible_return_updates(updates, cutoff, policy)
        candidates.sort(key=lambda u: u['effective_s'])
        chosen = candidates[-1] if candidates else None
    active = None
    outgoing = None
    onset = None
    count = 0
    was = False
    env = []
    prev = set()
    activation_overlap = None
    max_penetration = 0.0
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
    samples = {k: [] for k in names}
    aero = Aerodynamics()
    vel = np.zeros(6)
    gb = model.geom('ball').id
    gr = model.geom('racket_geom').id
    duration = config.hit_time_s + follow
    next_sample = 0.0
    while True:
        t = float(data.time)
        # Only a command whose effect time has elapsed can move the racket.
        if t >= cutoff - 1e-12 and chosen is not None:
            active = chosen
        if active is not None:
            plan = active['result']['return_plan']
            n = np.asarray(plan['normal'])
            u = np.asarray(plan['surface_velocity'])
            position, velocity = stroke_state(plan, active[policy + '_point'], t, cutoff)
            data.qpos[rq : rq + 3] = position
            data.qpos[rq + 3 : rq + 7] = _quat_from_z(n)
            data.qvel[rv : rv + 3] = velocity
            data.qvel[rv + 3 : rv + 6] = 0
        else:
            data.qpos[rq : rq + 3] = [0, 0, -10]
            data.qvel[rv : rv + 6] = 0
        m.mj_forward(model, data)
        m.mj_objectVelocity(model, data, m.mjtObj.mjOBJ_BODY, ball, vel, 0)
        others = set()
        for j in range(data.ncon):
            c = data.contact[j]
            ids = {int(c.geom1), int(c.geom2)}
            if gb in ids:
                others.update(ids - {gb})
        touching = gr in others
        penetration = max(
            (
                -float(data.contact[j].dist)
                for j in range(data.ncon)
                if {int(data.contact[j].geom1), int(data.contact[j].geom2)} == {gb, gr}
            ),
            default=0.0,
        )
        max_penetration = max(max_penetration, penetration)
        if active is not None and activation_overlap is None:
            activation_overlap = max(0.0, penetration)
        if touching and not was:
            count += 1
            if onset is None:
                onset = t
        if was and not touching and outgoing is None:
            outgoing = dict(
                time_s=t,
                position=data.qpos[bq : bq + 3].tolist(),
                velocity=vel[3:].tolist(),
                spin=vel[:3].tolist(),
            )
        for other in others - prev - {gr}:
            env.append(
                dict(
                    time_s=t,
                    object=model.geom(other).name,
                    position=data.qpos[bq : bq + 3].tolist(),
                )
            )
        if t + 1e-10 >= next_sample or t >= duration - 1e-10:
            vals = (
                t,
                data.qpos[bq : bq + 3],
                vel[3:],
                vel[:3],
                data.qpos[bq + 3 : bq + 7],
                data.qpos[rq : rq + 3],
                data.qpos[rq + 3 : rq + 7],
                touching,
            )
            for name, value in zip(names, vals):
                samples[name].append(np.asarray(value).tolist())
            next_sample += 1 / 120
        if t >= duration - 1e-10:
            break
        # Resolve table and racket with the same shared contact step throughout,
        # including absent/late-command worlds; no per-outcome timestep tuning.
        model.opt.timestep = min(
            contact_dt, duration - t, cutoff - t if t < cutoff - 1e-12 else float('inf')
        )
        force, torque = aero.wrench(vel[3:], vel[:3])
        data.xfrc_applied[ball, :3] = force
        data.xfrc_applied[ball, 3:] = torque
        m.mj_step(model, data)
        was = touching
        prev = others
    table_hits = [
        event
        for event in env
        if event['object'] == 'table' and (onset is None or event['time_s'] < onset)
    ]
    own_hits = [
        event for event in table_hits if config.receiving_side * event['position'][0] > RADIUS
    ]
    legal_receive = bool(onset is not None and len(table_hits) == 1 and len(own_hits) == 1)
    return dict(
        xml=xml,
        incoming_timestep_s=contact_dt,
        contact_timestep_s=contact_dt,
        **samples,
        contact_count=count,
        contact_time=onset,
        outgoing=outgoing,
        environment_contacts=env,
        hit_time_s=hit_time,
        receive_after_bounce=config.receive_after_bounce,
        receive_commit_reason=receive_reason,
        legal_receive=legal_receive if config.receive_after_bounce else None,
        incoming_table_contacts=table_hits,
        committed_update=None if chosen is None else chosen['id'],
        commit_cutoff_s=cutoff,
        activation_s=None if chosen is None else cutoff,
        activation_overlap_m=activation_overlap,
        max_racket_penetration_m=max_penetration,
        note='Independent native contact; only launch initializes ball. Latest effective plan before deadline-40ms frozen; prediction-only retracted placement at commit then continuous C2 approach to solved contact; no truth-dependent repositioning. Shared contact-resolution step throughout incoming and outgoing execution. No world feedback.',
    )
