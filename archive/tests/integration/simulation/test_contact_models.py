import numpy as np
import pytest
from ping_pong_sim.physics.ball_physics import MASS, INERTIA, TIMESTEP
from ping_pong_sim.physics.contact_models import InabaTableContact, RubberNormalRestitution
from ping_pong_sim.physics.literature_models import UnsupportedRegime
from ping_pong_sim.simulation.playground_world import World
import mujoco


def test_figure_assignment_and_kmh_conversion():
    plastic = InabaTableContact().parameters([5, 0, -28 / 3.6], [0, -200, 0])
    cell = InabaTableContact('celluloid').parameters([5, 0, -28 / 3.6], [0, -200, 0])
    assert plastic['restitution'] == pytest.approx(1.0002 - 0.0058 * 28)
    assert cell['restitution'] == pytest.approx(1.0418 - 0.0096 * 28)
    assert plastic['restitution'] > cell['restitution']
    assert plastic['friction'] == pytest.approx(0.2526 + 0.0011 * 3.6 * 9)


def test_instantaneous_reference_is_passive():
    v, w = np.array([5.0, 0, -5]), np.array([0.0, -200, 0])
    after, spin, p = InabaTableContact().rebound(v, w)
    before = 0.5 * MASS * np.dot(v, v) + 0.5 * INERTIA * np.dot(w, w)
    energy = 0.5 * MASS * np.dot(after, after) + 0.5 * INERTIA * np.dot(spin, spin)
    assert after[2] == pytest.approx(-p['restitution'] * v[2])
    assert energy < before


@pytest.mark.parametrize(
    'v,w', [([5, 0, -1], [0, -100, 0]), ([5, 0, -5], [0, 100, 0]), ([5, 1, -5], [0, -100, 0])]
)
def test_contact_rejects_unsupported_regimes(v, w):
    with pytest.raises(UnsupportedRegime):
        InabaTableContact().parameters(v, w)


@pytest.mark.parametrize('speed', [3.0, 5.0, 8.0])
def test_mujoco_adapter_matches_empirical_normal_target(speed):
    w = World(aerodynamics=False, table_contact=InabaTableContact())
    w.data.qpos[w.ball_q : w.ball_q + 3] = [-0.5, 0.4, 0.79]
    w.data.qvel[:] = 0
    w.data.qvel[w.ball_v : w.ball_v + 3] = [5, 0, -speed]
    w.data.qvel[w.ball_v + 4] = -100
    mujoco.mj_forward(w.model, w.data)
    for _ in range(round(0.02 / TIMESTEP)):
        w.step()
        if (
            w.table_contact_events
            and w.data.qvel[w.ball_v + 2] > 0
            and w.data.qpos[w.ball_q + 2] > 0.7802
        ):
            break
    assert len(w.table_contact_events) == 1
    p = w.table_contact_events[0]
    actual = w.data.qvel[w.ball_v + 2] / p['normal_speed_m_s']
    assert abs(actual - p['restitution']) < 0.02
    w.reset()
    np.testing.assert_array_equal(w.model.pair_solref, w._initial_pair_solref)
    np.testing.assert_array_equal(w.model.pair_friction, w._initial_pair_friction)


def test_rubber_fit_requires_explicit_mechanical_input():
    a = RubberNormalRestitution(1.0)  # Synthetic unit test value, not our robot's real blade.
    assert a.coefficient(10) == pytest.approx(1.19 * 0.88 * 10 ** (-0.25))
    with pytest.raises(ValueError):
        RubberNormalRestitution(0)
    with pytest.raises(UnsupportedRegime):
        a.coefficient(40)
