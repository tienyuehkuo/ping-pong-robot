import numpy as np
import pytest
from ping_pong_sim.demos.inverse_contact_demo import make_case, _state, _paddle_center
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.demos.inverse_contact_demo import CONTACT


def test_seeded_case_and_both_target_modes():
    a = make_case(13, 'reachable', budget=64)
    b = make_case(13, 'reachable', budget=64)
    np.testing.assert_array_equal(a['vin'], b['vin'])
    assert a['report']['target_witness_disclosed'] is False
    assert a['report']['requested'] == b['report']['requested']
    x = make_case(13, 'arbitrary', budget=64)
    assert x['report']['mode'] == 'arbitrary'
    assert not np.allclose(
        a['report']['requested']['velocity_direction'],
        x['report']['requested']['velocity_direction'],
    )


def test_paddle_front_face_is_tangent_at_contact_and_translates():
    n = np.array([0.0, 0.0, 1.0])
    u = np.array([2.0, -1.0, 0.5])
    center = _paddle_center(n, u, 0.0)
    np.testing.assert_allclose(center + (RADIUS + 0.008) * n, CONTACT)
    np.testing.assert_allclose(_paddle_center(n, u, 0.3), center + 0.3 * u)


def test_reachable_witness_always_approaches_surface_for_seed_range():
    for seed in range(24):
        case = make_case(seed, 'reachable', budget=32)
        assert case['witness_normal_velocity'] < 0


def test_reweighting_changes_scales_without_changing_seeded_case():
    base = make_case(7, 'reachable', scales=(0.6, 0.25, 45.0, 0.4), budget=128)
    tuned = make_case(7, 'reachable', scales=(3.0, 0.08, 150.0, 0.05), budget=128)
    np.testing.assert_array_equal(base['vin'], tuned['vin'])
    np.testing.assert_array_equal(base['win'], tuned['win'])
    assert base['report']['requested'] == tuned['report']['requested']
    assert tuned['target'].speed.scale == 3.0
    assert tuned['target'].velocity_direction.scale == 0.08
    assert tuned['target'].spin_rate.scale == 150.0
    assert tuned['target'].spin_direction.scale == 0.05
    assert base['report']['normalized_errors'] != tuned['report']['normalized_errors']


def test_arbitrary_mode_preserves_independent_requested_target():
    c = make_case(99, 'arbitrary', budget=64)
    assert set(c['report']['requested']) == {
        'speed',
        'velocity_direction',
        'spin_rate',
        'spin_direction',
    }
    assert c['report']['status'] in ('target_met', 'best_effort', 'no_valid_candidate')
    if c['result'].candidate:
        assert set(c['report']['errors']) == {
            'speed',
            'velocity_direction',
            'spin_rate',
            'spin_direction',
        }


@pytest.mark.parametrize('mode', ['bad', ''])
def test_mode_validation(mode):
    with pytest.raises(ValueError):
        make_case(1, mode)


def test_scales_are_validated():
    with pytest.raises(ValueError):
        make_case(1, scales=(1, 0, 1, 1))


def test_arbitrary_directions_are_three_dimensional():
    case = make_case(19, 'arbitrary', budget=32)
    requested = case['report']['requested']
    assert abs(requested['velocity_direction'][2]) > 0.001
    assert abs(requested['spin_direction'][2]) > 0.001


def test_native_renderer_full_paths_and_contact(tmp_path):
    import os

    if os.environ.get('TEST_NATIVE_RENDER') != '1':
        pytest.skip('set TEST_NATIVE_RENDER=1 with a supported graphics backend')
    from ping_pong_sim.demos.inverse_contact_demo import Renderer
    from PIL import Image

    renderer = Renderer()
    try:
        case = make_case(19, 'arbitrary')
        for camera in ('oblique', 'side', 'top'):
            case['camera'] = camera
            image = renderer.frame(case, 0.0)
            assert image.shape == (600, 900, 3)
            pixels = image.astype(float)
            cyan = (pixels[:, :, 1] > pixels[:, :, 0] + 60) & (
                pixels[:, :, 2] > pixels[:, :, 0] + 60
            )
            orange = (pixels[:, :, 0] > pixels[:, :, 1] + 60) & (
                pixels[:, :, 1] > pixels[:, :, 2] + 20
            )
            magenta = (pixels[:, :, 0] > pixels[:, :, 1] + 60) & (
                pixels[:, :, 2] > pixels[:, :, 1] + 60
            )
            assert cyan.sum() > 10
            assert orange.sum() > 10
            assert magenta.sum() > 10
            assert np.isfinite(renderer.camera.distance)
            Image.fromarray(image).save(tmp_path / ('inverse-contact-' + camera + '.png'))
        segments = renderer._segments(case)
        assert len(segments) > 60
        np.testing.assert_allclose(renderer.data.mocap_pos[0], _state(case, 0.0)[0])
    finally:
        renderer.close()


def test_demo_records_contact_and_replays_independent_states():
    c = make_case(7, 'reachable')
    clip = c['interaction']
    assert clip['contact_count'] > 0
    assert clip['measured_outgoing_velocity'] is not None
    for t in (float(clip['times'][0]), float(clip['times'][-1])):
        p, v, w = _state(c, t)
        i = 0 if t < 0 else -1
        np.testing.assert_allclose(p, clip['positions'][i])
        np.testing.assert_allclose(v, clip['velocities'][i])
        np.testing.assert_allclose(w, clip['spins'][i])
    assert not np.array_equal(clip['velocities'][-1], c['result'].candidate.replay.velocity)
    assert np.linalg.norm(clip['racket_positions'][-1] - clip['racket_positions'][0]) > 0.01


def test_playback_uses_buffered_native_frames_not_sparse_polling():
    from ping_pong_sim.demos.inverse_contact_demo import HTML

    assert 'requestAnimationFrame(animate)' in HTML
    assert 'setInterval' not in HTML
    assert "api('/clip?camera='" in HTML
    assert 'ctx.drawImage(images[lo]' in HTML
