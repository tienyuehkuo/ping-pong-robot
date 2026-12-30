"""Independent native free-flight stepping, without predictor state substitution."""

import mujoco
import numpy as np
from ping_pong_sim.simulation.bearing_scene import XML
from ping_pong_sim.physics.ball_physics import Aerodynamics


def world_samples(state, times):
    """Actually step a free MuJoCo sphere; no predictor state substitution."""
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    data.qpos[:3] = state.position
    data.qvel[:3] = state.velocity
    data.qvel[3:6] = state.spin  # identity initial orientation
    aero = Aerodynamics()
    ball = model.body('ball').id
    velocity = np.zeros(6)
    positions, spins = [], []
    mujoco.mj_forward(model, data)
    for t in times:
        while data.time < t - 1e-12:
            model.opt.timestep = min(0.0001, t - data.time)
            mujoco.mj_step1(model, data)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, velocity, 0)
            force, torque = aero.wrench(velocity[3:], velocity[:3])
            data.xfrc_applied[ball, :3] = force
            data.xfrc_applied[ball, 3:] = torque
            mujoco.mj_step2(model, data)
        mujoco.mj_forward(model, data)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, velocity, 0)
        positions.append(data.qpos[:3].copy())
        spins.append(velocity[:3].copy())
    return model, data, np.asarray(positions), np.asarray(spins)
