import json
import numpy as np
import pytest
from PIL import Image

from ping_pong_sim.demos.contact_demo import (
    HALF_WINDOW,
    IMPACT_CENTER,
    export_demo,
    orientation_at,
    render_frame,
    sample_cases,
    state_at,
)
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact


def test_seed_reproducibility_and_unfiltered_random_states():
    a, b = sample_cases(7, 6), sample_cases(7, 6)
    assert {c.result.regime for c in a} == {'sliding', 'sliding_to_sticking'}
    for x, y in zip(a, b):
        np.testing.assert_array_equal(x.velocity, y.velocity)
        np.testing.assert_array_equal(x.spin, y.spin)
        assert x.velocity[2] < 0
    assert len({tuple(c.spin) for c in a}) == 6
    assert not np.array_equal(a[0].velocity, sample_cases(8, 1)[0].velocity)


def test_all_balls_hit_same_surface_point_with_correct_one_sided_states():
    for c in sample_cases(42, 20):
        p, v, w = state_at(c, 0)
        np.testing.assert_array_equal(p, IMPACT_CENTER)
        np.testing.assert_array_equal(v, c.result.velocity)
        np.testing.assert_array_equal(w, c.result.spin)
        eps = 1e-8
        before = (state_at(c, -eps)[0] - state_at(c, -2 * eps)[0]) / eps
        after = (state_at(c, 2 * eps)[0] - state_at(c, eps)[0]) / eps
        np.testing.assert_allclose(before, c.velocity, atol=2e-6)
        np.testing.assert_allclose(after, c.result.velocity, atol=2e-6)
        for t in np.linspace(-HALF_WINDOW, HALF_WINDOW, 21):
            assert state_at(c, t)[0][2] >= IMPACT_CENTER[2] - 1e-12
        r = predict_contact(c.velocity, c.spin, SurfaceContact(), ContactLaw(0.8, 0.3))
        np.testing.assert_array_equal(c.result.velocity, r.velocity)
        np.testing.assert_array_equal(c.result.spin, r.spin)


def test_orientation_is_continuous_and_proper_rotation():
    c = sample_cases()[1]
    np.testing.assert_array_equal(orientation_at(c, 0), np.eye(3))
    for t in (-0.1, -0.05, 0.05, 0.1):
        q = orientation_at(c, t)
        np.testing.assert_allclose(q.T @ q, np.eye(3), atol=1e-14)
        assert np.linalg.det(q) == pytest.approx(1)
    assert np.linalg.norm(orientation_at(c, -1e-10) - orientation_at(c, 1e-10)) < 1e-6


def test_render_incoming_impact_and_outgoing_are_distinct():
    c = sample_cases()[0]
    frames = [render_frame(c, t) for t in (-0.1, 0, 0.1)]
    assert all(f.size == (960, 640) for f in frames)
    assert len({f.tobytes() for f in frames}) == 3


def test_gif_and_json_export(tmp_path):
    path = tmp_path / 'contact.gif'
    report = export_demo(path, seed=7, count=1, fps=5)
    assert report == json.loads(path.with_suffix('.json').read_text())
    with Image.open(path) as im:
        assert im.is_animated
        assert im.n_frames == 11
        assert im.info['loop'] == 0
        im.seek(5)
        assert im.info['duration'] == 450
        im.seek(10)
        assert im.info['duration'] == 550
    assert report['surface_contact_point'] == [0, 0, 0]
    assert report['flight_playback_speed'] == 0.1


@pytest.mark.parametrize(
    'kwargs',
    [dict(count=0), dict(count=51), dict(friction=-1), dict(restitution=2), dict(restitution=0)],
)
def test_invalid_sampling(kwargs):
    with pytest.raises(ValueError):
        sample_cases(**kwargs)


def test_invalid_export_and_time(tmp_path):
    with pytest.raises(ValueError):
        export_demo(tmp_path / 'x.gif', fps=0)
    with pytest.raises(ValueError):
        export_demo(tmp_path / 'x.gif', fps=30)
    with pytest.raises(ValueError):
        state_at(sample_cases()[0], 1)
