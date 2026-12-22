import json, os
import numpy as np
import pytest
from ping_pong_sim.demos.calibrated_comparison import make_comparison, CalibratedRenderer
from ping_pong_sim.demos.solver_comparison import ComparisonServer


@pytest.fixture(scope='module')
def comparison():
    return make_comparison(0, budget=120)


def test_same_shot_independent_world_and_explicit_models(comparison):
    c = comparison
    s = c['report']['shared']
    a, b = c['cases'].values()
    assert s['budget_per_controller'] == 120
    assert a['interaction'] is not b['interaction']
    for case in (a, b):
        np.testing.assert_array_equal(case['interaction']['positions'][0], s['initial']['position'])
        assert case['interaction']['contact_count'] == 1
        assert case['interaction']['metadata']['gravity'] == [0, 0, -9.81]
        assert case['interaction']['times'][-1] >= 1.5
        assert len(case['predicted']) == 160
    assert c['report']['solvers']['baseline']['law']['restitution'] == 0.8
    assert c['report']['solvers']['calibrated']['law']['slip_removal'] < 1
    json.dumps(c['report'], allow_nan=False)


def test_plans_finish_before_world(monkeypatch, comparison):
    import ping_pong_sim.demos.calibrated_comparison as m

    seq = []
    real = m.search_direct_contact

    def plan(*a, **k):
        seq.append('plan')
        return real(*a, **k)

    def world(*a, **k):
        seq.append('world')
        return comparison['cases']['baseline']['interaction']

    monkeypatch.setattr(m, 'search_direct_contact', plan)
    monkeypatch.setattr(m, 'execute', world)
    m.make_comparison(0, budget=30)
    assert seq == ['plan', 'plan', 'world', 'world']


@pytest.mark.parametrize('seed', [-1, True, 324, 1.5])
def test_invalid_shot(seed):
    with pytest.raises(ValueError):
        make_comparison(seed, budget=30)


def test_server_factory_hooks(comparison):
    s = ComparisonServer(
        port=0,
        seed=0,
        comparison_factory=lambda seed: comparison,
        renderer_factory=CalibratedRenderer,
        html_resource='calibrated_comparison.html',
    )
    try:
        assert s.comparison is comparison and s.renderer_factory is CalibratedRenderer
    finally:
        s.http.server_close()


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native display opt-in')
def test_native_frame_differences(comparison):
    r = CalibratedRenderer()
    try:
        a = r.frame(comparison, -0.04)
        b = r.frame(comparison, 0.3)
        assert a.shape == b.shape == (600, 1800, 3)
        assert np.mean(np.abs(a[:, :900].astype(float) - b[:, :900])) > 0.001
        assert np.mean(np.abs(a[:, 900:].astype(float) - b[:, 900:])) > 0.001
    finally:
        r.close()
