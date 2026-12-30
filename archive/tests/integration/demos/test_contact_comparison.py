"""Independent MuJoCo recording, comparison metrics and HTTP contract."""

import ping_pong_sim.simulation.contact_material as contact_material

from contextlib import contextmanager
import json
import threading
from urllib.error import HTTPError
from urllib.request import urlopen

import numpy as np
import pytest

import ping_pong_sim.demos.contact_comparison as comparison
from ping_pong_sim.physics.ball_physics import TIMESTEP, MASS, INERTIA


@contextmanager
def server(builder=comparison.build_clip):
    http = comparison.ComparisonServer(('127.0.0.1', 0), comparison.make_handler(builder))
    thread = threading.Thread(target=http.serve_forever, daemon=True)
    thread.start()
    try:
        yield f'http://127.0.0.1:{http.server_port}'
    finally:
        http.shutdown()
        http.server_close()
        thread.join(timeout=3)


def test_real_simulation_contact_samples_and_error_metrics():
    c = comparison.build_clip(7)
    m, frames = c['metrics'], c['frames']
    assert m['contact_count'] == 1
    assert m['pre_impulse_verified'] and m['applied_contact_steps'] > 0
    raw = comparison.sample_cases(7, 1)[0]
    np.testing.assert_allclose(m['incoming_velocity'], raw.velocity, atol=1e-10)
    np.testing.assert_allclose(m['incoming_spin'], raw.spin, atol=1e-10)
    assert 0 < c['impact_time'] < c['separation_time'] < 0.11
    assert 0 < m['max_penetration_m'] < 0.002
    assert m['contact_duration_s'] == pytest.approx(c['separation_time'] - c['impact_time'])
    times = np.array([f['time'] for f in frames])
    assert np.all(np.diff(times) > 0)
    onset = next(f for f in frames if f['touching'])
    separated = next(f for f in frames if f['time'] == c['separation_time'])
    assert onset['time'] == c['impact_time']
    np.testing.assert_allclose(onset['simulation']['velocity'], m['incoming_velocity'])
    np.testing.assert_allclose(onset['prediction']['velocity'], m['predicted_velocity'])
    np.testing.assert_allclose(separated['simulation']['velocity'], m['simulated_velocity'])
    assert m['velocity_error_m_s'] == pytest.approx(
        np.linalg.norm(np.array(m['predicted_velocity']) - m['simulated_velocity'])
    )
    assert m['spin_error_rad_s'] == pytest.approx(
        np.linalg.norm(np.array(m['predicted_spin']) - m['simulated_spin'])
    )
    # Important: don't disguise an actual disagreement as a matching replay.
    assert m['velocity_error_m_s'] > 0.1
    contact_times = times[[f['touching'] for f in frames]]
    np.testing.assert_allclose(np.diff(contact_times), TIMESTEP, atol=1e-12)
    for f in frames:
        for mode in ('prediction', 'simulation'):
            assert np.linalg.norm(f[mode]['quaternion']) == pytest.approx(1.0, abs=1e-10)
    json.dumps(c, allow_nan=False)


def test_frictionless_spin_and_tangential_velocity_preserved():
    c = comparison.build_clip(8, friction=0)
    m = c['metrics']
    np.testing.assert_allclose(m['simulated_velocity'][:2], m['incoming_velocity'][:2], atol=1e-12)
    np.testing.assert_allclose(m['simulated_spin'], m['incoming_spin'], atol=1e-9)
    assert abs(m['measured_restitution'] - contact_material.REFERENCE_E) < 0.04
    before = 0.5 * MASS * np.dot(
        m['incoming_velocity'], m['incoming_velocity']
    ) + 0.5 * INERTIA * np.dot(m['incoming_spin'], m['incoming_spin'])
    after = 0.5 * MASS * np.dot(
        m['simulated_velocity'], m['simulated_velocity']
    ) + 0.5 * INERTIA * np.dot(m['simulated_spin'], m['simulated_spin'])
    assert after < before


def test_reference_not_fitted_and_world_independent_of_prediction(monkeypatch):
    original = comparison.build_clip(9)
    core = comparison.predict_contact

    def changed(v, w, surface, law):
        # Deliberately wrong prediction; actual MuJoCo state must remain identical.
        return core(v, w, surface, comparison.ContactLaw(0.0, 0.0))

    monkeypatch.setattr(comparison, 'predict_contact', changed)
    changed_clip = comparison.build_clip(9)
    assert (
        original['metrics']['predicted_velocity'] != changed_clip['metrics']['predicted_velocity']
    )
    assert (
        original['metrics']['simulated_velocity'] == changed_clip['metrics']['simulated_velocity']
    )
    assert original['metrics']['simulated_spin'] == changed_clip['metrics']['simulated_spin']
    assert [f['simulation'] for f in original['frames']] == [
        f['simulation'] for f in changed_clip['frames']
    ]
    assert original['parameters']['restitution_reference'] == contact_material.REFERENCE_E


def test_half_timestep_is_measured_not_an_alias():
    a = comparison.build_clip(7, friction=0, dt=TIMESTEP)
    b = comparison.build_clip(7, friction=0, dt=TIMESTEP / 2)
    assert a['metrics']['simulated_velocity'] != b['metrics']['simulated_velocity']
    assert abs(b['metrics']['measured_restitution'] - contact_material.REFERENCE_E) < 0.02
    assert b['parameters']['timestep_s'] == TIMESTEP / 2


@pytest.mark.parametrize(
    'kwargs',
    [
        dict(seed=-1),
        dict(seed=True),
        dict(seed=2**32),
        dict(friction=float('nan')),
        dict(friction=-1),
        dict(friction=2),
        dict(dt=0.1),
    ],
)
def test_invalid_simulation_inputs(kwargs):
    with pytest.raises(ValueError):
        comparison.build_clip(**kwargs)


def test_http_serves_ui_and_real_clip():
    with server() as url:
        with urlopen(url) as response:
            html = response.read().decode()
            assert response.headers['Content-Type'].startswith('text/html')
            assert 'MuJoCo' in html
        with urlopen(url + '/api/clip?seed=8&friction=0') as response:
            c = json.load(response)
            assert c['seed'] == 8 and c['parameters']['friction'] == 0
            assert c['metrics']['contact_count'] == 1


@pytest.mark.parametrize(
    'query', ['seed=-1', 'friction=nan', 'dt=1', 'seed=1&seed=2', 'bogus=1', 'seed=']
)
def test_http_rejects_bad_inputs(query):
    with server(lambda **kw: pytest.fail('Invalid query reached worker')) as url:
        with pytest.raises(HTTPError) as error:
            urlopen(url + '/api/clip?' + query)
        assert error.value.code == 400
        assert 'error' in json.load(error.value)


def test_worker_error_is_reported_without_fabricated_data():
    def bad(**kw):
        raise RuntimeError('simulation unavailable')

    with server(bad) as url:
        with pytest.raises(HTTPError) as error:
            urlopen(url + '/api/clip')
        assert error.value.code == 500
        result = json.load(error.value)
        assert 'simulation unavailable' in result['error'] and 'frames' not in result


def test_busy_request_does_not_queue_simulation_or_block_ui():
    entered, finish = threading.Event(), threading.Event()

    def waiting(**kw):
        entered.set()
        finish.wait(5)
        return {'ok': True}

    with server(waiting) as url:
        errors = []

        def first():
            try:
                with urlopen(url + '/api/clip', timeout=8) as response:
                    response.read()
            except Exception as exc:
                errors.append(exc)

        thread = threading.Thread(target=first)
        thread.start()
        try:
            assert entered.wait(3)
            with pytest.raises(HTTPError) as error:
                urlopen(url + '/api/clip', timeout=1)
            assert error.value.code == 429
            with urlopen(url, timeout=1) as response:
                assert response.status == 200
        finally:
            finish.set()
            thread.join(timeout=5)
        assert not errors


@pytest.mark.skipif(
    __import__('os').environ.get('TEST_BROWSER') != '1'
    or __import__('os').environ.get('TEST_NATIVE_RENDER') != '1',
    reason='Opt-in native MuJoCo and Chromium integration',
)
def test_browser_interaction_with_actual_mujoco_clip(tmp_path):
    import subprocess
    from pathlib import Path

    with server() as url:
        completed = subprocess.run(
            [
                'node',
                str(Path(__file__).with_name('contact_comparison_browser_check.cjs')),
                url,
                str(tmp_path / 'comparison.png'),
            ],
            check=True,
            capture_output=True,
            text=True,
            timeout=240,
        )
    assert 'interactive contact browser checks passed' in completed.stdout


def test_timed_out_render_keeps_compute_admission_until_worker_finishes(monkeypatch):
    class Future:
        callback = None

        def result(self, timeout):
            raise comparison.FutureTimeout()

        def add_done_callback(self, callback):
            self.callback = callback

    future = Future()

    class Pool:
        def submit(self, *args):
            return future

        def shutdown(self, **kwargs):
            pass

    monkeypatch.setattr(comparison, 'ProcessPoolExecutor', lambda **kwargs: Pool())
    with server(lambda **kw: {'ok': True}) as url:
        with pytest.raises(HTTPError) as error:
            urlopen(url + '/api/render')
        assert error.value.code == 504
        with pytest.raises(HTTPError) as error:
            urlopen(url + '/api/clip')
        assert error.value.code == 429
        assert error.value.headers['Retry-After'] == '1'
        future.callback(future)
        with urlopen(url + '/api/clip') as response:
            assert json.load(response) == {'ok': True}
