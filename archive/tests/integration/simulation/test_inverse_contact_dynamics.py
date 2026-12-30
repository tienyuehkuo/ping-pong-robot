import numpy as np

from ping_pong_sim.simulation.inverse_contact_dynamics import build_interaction


def case(**kw):
    params = dict(
        velocity=[0, 0, -8],
        spin=[0, 20, 0],
        normal=[0, 0, 1],
        surface_velocity=[0, 0, 0],
        lead=0.08,
        follow=0.14,
        dt=1 / 16000,
    )
    params.update(kw)
    return build_interaction(**params)


def test_native_stepped_contact_and_shapes():
    r = case()
    assert r['contact_count'] == 1
    assert r['contact_time'] is not None
    assert r['measured_outgoing_velocity'] is not None
    assert r['measured_outgoing_velocity'][2] > 0
    for key in (
        'positions',
        'velocities',
        'spins',
        'quaternions',
        'racket_positions',
        'racket_quaternions',
    ):
        assert r[key].shape[0] == len(r['times'])
    assert r['contact'].any()


def test_oriented_approach_and_translating_surface_changes_outcome():
    n = np.array([1.0, 0.0, 0.0])
    base = case(velocity=-8 * n, normal=n, spin=[0, 0, 30])
    moving = case(velocity=-8 * n, normal=n, spin=[0, 0, 30], surface_velocity=[-2, 0, 0])
    assert base['contact_count'] == moving['contact_count'] == 1
    assert (
        np.linalg.norm(base['measured_outgoing_velocity'] - moving['measured_outgoing_velocity'])
        > 0.05
    )


def test_full_approach_path_produces_only_one_contact():
    result = case()
    assert result['contact_count'] == 1


def test_incoming_state_is_not_predictor_overwritten():
    v = np.array([0.0, 0.0, -8.0])
    r = case(velocity=v, spin=[0, 0, 0])
    pre = np.flatnonzero(r['times'] < r['contact_time'])[-1]
    assert np.allclose(r['velocities'][pre], v, atol=1e-7)
    assert np.allclose(r['positions'][0], [0, 0, 1.2] - v * 0.08, atol=1e-8)


def test_timestep_refinement_keeps_contact_outcome_close():
    coarse = case(dt=1 / 16000)
    fine = case(dt=1 / 32000)
    assert coarse['contact_count'] == fine['contact_count'] == 1
    assert (
        np.linalg.norm(coarse['measured_outgoing_velocity'] - fine['measured_outgoing_velocity'])
        < 0.7
    )


def test_tangential_racket_motion_imparts_tangential_impulse():
    stationary = case(velocity=[0, 0, -8], spin=[0, 0, 0], surface_velocity=[0, 0, 0])
    moving = case(velocity=[0, 0, -8], spin=[0, 0, 0], surface_velocity=[1, 0, 0])
    assert stationary['contact_count'] == moving['contact_count'] == 1
    assert (
        moving['measured_outgoing_velocity'][0] > stationary['measured_outgoing_velocity'][0] + 0.05
    )


def test_galilean_boost_invariance_of_contact_response():
    v = np.array([0.0, 0.0, -8.0])
    u = np.array([0.6, 0.0, 0.0])
    boost = np.array([2.0, -0.7, 0.0])
    a = case(velocity=v, spin=[0, 0, 0], surface_velocity=u)
    b = case(velocity=v + boost, spin=[0, 0, 0], surface_velocity=u + boost)
    assert a['contact_count'] == b['contact_count'] == 1
    assert np.allclose(
        b['measured_outgoing_velocity'] - a['measured_outgoing_velocity'], boost, atol=0.15
    )
