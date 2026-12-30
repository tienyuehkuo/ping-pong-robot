"""Reproducible numerical probes; none constitute physical calibration."""

import json
import hashlib
import platform
import subprocess
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
import mujoco
import numpy as np
from ping_pong_sim.simulation.playground_world import World
from ping_pong_sim.physics.ball_physics import (
    Aerodynamics,
    CONTACT_SOLREF,
    CONTACT_SOLIMP,
    INERTIA,
    MASS,
    TIMESTEP,
)


def drop(height=0.3, dt=TIMESTEP):
    if not np.isfinite([height, dt]).all() or min(height, dt) <= 0:
        raise ValueError('Drop height and timestep must be finite and positive')
    w = World(aerodynamics=False)
    w.model.opt.timestep = dt
    w.data.qpos[w.ball_q : w.ball_q + 3] = [-0.5, 0.4, 0.78 + height]
    w.data.qvel[:] = 0
    mujoco.mj_forward(w.model, w.data)
    peak = None
    low = 10.0
    impact_speed = None
    outgoing_speed = None
    contacts = 0
    trajectory = []
    previous_v = 0.0
    table = w.model.geom('table').id
    ball = w.model.geom('ball_geom').id
    for _ in range(int(2 / dt)):
        w.step()
        z = float(w.data.qpos[w.ball_q + 2])
        vz = float(w.data.qvel[w.ball_v + 2])
        low = min(low, z)
        touching = any({int(c.geom1), int(c.geom2)} == {table, ball} for c in w.data.contact)
        if touching:
            if impact_speed is None:
                impact_speed = -previous_v
            contacts += 1
        elif contacts and outgoing_speed is None and vz > 0:
            outgoing_speed = vz
        if outgoing_speed is not None and previous_v > 0 and vz <= 0:
            peak = z - 0.78
            break
        if len(trajectory) == 0 or w.data.time - trajectory[-1][0] >= 0.005:
            trajectory.append([float(w.data.time), z])
        previous_v = vz
    return {
        'height_m': height,
        'dt_s': dt,
        'rebound_height_m': peak,
        'height_ratio': None if peak is None else peak / height,
        'incoming_speed_m_s': impact_speed,
        'outgoing_speed_m_s': outgoing_speed,
        'effective_restitution': None if not outgoing_speed else outgoing_speed / impact_speed,
        'max_penetration_m': max(0.0, 0.78 - low),
        'contact_steps': contacts,
        'trajectory': trajectory,
    }


def racket_impact(
    speed=5.0,
    racket_speed=0.0,
    tangential_speed=0.0,
    friction=0.3,
    dt=TIMESTEP,
    spin=(0.0, 0.0, 0.0),
):
    """Isolated dynamic heavy slider: not an arm execution test or a rubber model."""
    if (
        not np.isfinite([speed, racket_speed, tangential_speed, friction, dt]).all()
        or dt <= 0
        or speed <= 0
        or speed + racket_speed <= 0
        or friction < 0
    ):
        raise ValueError('Invalid impact scenario')
    model = mujoco.MjModel.from_xml_string(f'''<mujoco>
      <option timestep="{dt}" gravity="0 0 0" integrator="implicitfast"/>
      <default><geom condim="{1 if friction == 0 else 3}" friction="{friction} 0 0" solref="{CONTACT_SOLREF}" solimp="{CONTACT_SOLIMP}"/></default>
      <worldbody>
        <body name="ball" pos=".2 0 0"><freejoint/>
          <inertial pos="0 0 0" mass="{MASS}" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/>
          <geom type="sphere" size=".02"/></body>
        <body name="racket"><joint type="slide" axis="1 0 0"/>
          <geom type="box" size=".015 .5 .5" mass="1000"/></body>
      </worldbody></mujoco>''')
    data = mujoco.MjData(model)
    data.qvel[0] = -speed
    data.qvel[1] = tangential_speed
    data.qvel[6] = racket_speed
    data.qvel[3:6] = spin
    initial_energy = 0.5 * MASS * (speed**2 + tangential_speed**2) + 0.5 * INERTIA * np.dot(
        spin, spin
    )
    contact = False
    min_gap = 10.0
    for _ in range(int(0.3 / dt)):
        mujoco.mj_step(model, data)
        min_gap = min(min_gap, float(data.qpos[0] - data.qpos[7] - 0.035))
        contact |= data.ncon > 0
        if contact and data.ncon == 0:
            break
    final_energy = 0.5 * MASS * np.dot(data.qvel[:3], data.qvel[:3]) + 0.5 * INERTIA * np.dot(
        data.qvel[3:6], data.qvel[3:6]
    )
    return {
        'speed_m_s': speed,
        'racket_speed_m_s': racket_speed,
        'tangential_speed_m_s': tangential_speed,
        'initial_spin_rad_s': list(spin),
        'friction': friction,
        'dt_s': dt,
        'contact_observed': bool(contact),
        'outgoing_velocity': data.qvel[:3].tolist(),
        'outgoing_spin_body_rad_s': data.qvel[3:6].tolist(),
        'effective_restitution': float((data.qvel[0] - data.qvel[6]) / (speed + racket_speed)),
        'max_penetration_m': max(0.0, -min_gap),
        'separated_on_front': bool(data.qpos[0] - data.qpos[7] > 0.035),
        'initial_ball_energy_J': float(initial_energy),
        'final_ball_energy_J': float(final_energy),
        'initial_system_energy_J': float(initial_energy + 0.5 * 1000 * racket_speed**2),
        'final_system_energy_J': float(final_energy + 0.5 * 1000 * data.qvel[6] ** 2),
    }


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    sources = [
        'src/ping_pong_sim/demos/playground.py',
        'src/ping_pong_sim/physics/ball_physics.py',
        'src/ping_pong_sim/experiments/physics/physics_audit.py',
        'tests/integration/simulation/test_playground.py',
        'tests/integration/simulation/test_ball_physics.py',
    ]
    source_hashes = {p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in sources}
    results = [
        drop(h, dt)
        for h in [0.1, 0.3, 0.6]
        for dt in [TIMESTEP * 4, TIMESTEP * 2, TIMESTEP, TIMESTEP / 2, TIMESTEP / 4]
    ]
    out = Path('results/physics-audit')
    out.mkdir(parents=True, exist_ok=True)
    (out / 'drops.json').write_text(json.dumps(results, indent=2))
    impacts = [
        racket_impact(speed=s, racket_speed=u, dt=dt)
        for s in [2.0, 5.0, 10.0, 20.0, 30.0]
        for u in [0.0, 2.0]
        for dt in [TIMESTEP, TIMESTEP / 2]
    ]
    impacts += [racket_impact(tangential_speed=2.0, friction=f) for f in [0.0, 0.3]]
    impacts += [racket_impact(spin=(0.0, 0.0, s)) for s in [-100.0, 100.0]]
    (out / 'impacts.json').write_text(json.dumps(impacts, indent=2))
    summary = {
        'timestamp_utc': datetime.now(timezone.utc).isoformat(),
        'platform': platform.platform(),
        'python': platform.python_version(),
        'mujoco': mujoco.__version__,
        'base_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
        'source_sha256': source_hashes,
        'sources_unchanged_during_run': all(
            hashlib.sha256(Path(p).read_bytes()).hexdigest() == h for p, h in source_hashes.items()
        ),
        'contact_solref': CONTACT_SOLREF,
        'contact_solimp': CONTACT_SOLIMP,
        'nominal_timestep_s': TIMESTEP,
        'aerodynamics_defaults': asdict(Aerodynamics()),
        'real_world_validated': False,
        'drops': [{k: v for k, v in r.items() if k != 'trajectory'} for r in results],
        'impacts': impacts,
    }
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
