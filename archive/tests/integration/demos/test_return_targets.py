"""Requested target variety is deterministic and independent of solver outcomes."""

from dataclasses import asdict
import numpy as np
import pytest
from ping_pong_sim.scenarios.return_targets import scenario_target
from ping_pong_sim.demos.lab_app import configuration, Lab, page
from ping_pong_sim.demos.closed_loop_demo import generate_query
from ping_pong_sim.planning.return_planning import ReturnTarget
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.physics.world_profile import WORLD_PROFILE


def test_target_variety_repeatability_and_bounds():
    targets = [scenario_target(20261207, c) for c in range(0, 96, 2)]
    assert targets == [scenario_target(20261207, c) for c in range(0, 96, 2)]
    assert len(set(targets)) == 48
    assert scenario_target(42, 0) != targets[0]
    points = np.array([t.position for t in targets])
    assert np.ptp(points[:, 0]) > 0.6
    assert np.ptp(points[:, 1]) > 1.0
    assert np.ptp(points[:, 2]) == 0
    assert np.ptp([t.duration_s for t in targets]) > 0.14
    for t in targets:
        assert -1.2 <= t.x <= -0.45 and -0.6 <= t.y <= 0.6
        assert t.z - RADIUS == pytest.approx(WORLD_PROFILE.table_surface_z_m)
        assert abs(t.x) + 0.16 < WORLD_PROFILE.table_length_m / 2
        assert abs(t.y) + 0.16 < WORLD_PROFILE.table_width_m / 2
        assert 0.32 <= t.duration_s <= 0.5 and t.tolerance_m == 0.05


@pytest.mark.parametrize('side', [-1, 1])
def test_target_direction_follows_explicit_receiving_half(side):
    for c in range(24):
        a = scenario_target(42, c, side)
        b = scenario_target(42, c, -side)
        assert b.position == [-a.x, -a.y, a.z]
        assert b.duration_s == a.duration_s
        assert a.x * side < 0
        cfg = configuration(
            dict(seed=['42'], case=[str(c)], receiving_side=[str(side)]), physical=True
        )
        assert cfg['target'] == asdict(a)


def test_query_defaults_and_fixed_override_match_both_routes():
    class Demo:
        def generate(self, seed, case, mode, config, target):
            return dict(target=asdict(target))

    for c in [0, 2, 50]:
        query = dict(seed=['42'], case=[str(c)])
        config = configuration(query, physical=True)
        assert (
            config['target_mode'] == 'varied' and config['target_gallery_version'] == 'v2_tabletop'
        )
        assert generate_query(Demo(), query)['target'] == config['target']
        assert config['target'] == asdict(scenario_target(42, c))
    explicit = dict(target_x=['-.6'])
    assert configuration(explicit)['target_mode'] == 'fixed'
    assert configuration(explicit)['target']['x'] == -0.6
    for c in [0, 50]:
        q = dict(target_mode=['fixed'], case=[str(c)])
        assert configuration(q)['target'] == asdict(ReturnTarget())
    # UI sends displayed coordinates too: varied mode must ignore stale values.
    varied = dict(target_mode=['varied'], target_x=['-4'])
    assert configuration(varied)['target'] == asdict(scenario_target(20261207, 0))
    with pytest.raises(ValueError):
        configuration(dict(target_mode=['bogus']))


def test_recorded_config_and_ui_preserve_selected_target():
    cfg = configuration({}, physical=True)
    lab = Lab({'return': lambda config: (dict(target=config['target']), {})})
    run = lab.generate('return', cfg)
    assert run['target'] == run['provenance']['config']['target']
    assert run['provenance']['config']['target_gallery_version'] == 'v2_tabletop'
    html = page('return').decode()
    assert 'id="target_mode"' in html and 'Varied tabletop targets (default)' in html
    assert "'target_mode','target_x'" in html
    assert "$('target_'+key).value=batch.target[key]" in html
    assert 'window.targetControls?.()' in html


def test_resolved_target_reaches_physical_generator(monkeypatch):
    from ping_pong_sim.demos import timing_demo, closed_loop_demo

    calls = []

    def batch(seed, case, mode, config, **kwargs):
        calls.append(kwargs)
        return dict(target=asdict(kwargs['target'])), {}

    monkeypatch.setattr(timing_demo, 'make_batch', batch)
    config = configuration(dict(case=['50']), physical=True)
    run = Lab().generate('return', config)
    assert calls[-1]['physical']
    assert asdict(calls[-1]['target']) == config['target'] == run['target']
    monkeypatch.setattr(closed_loop_demo, 'make_batch', batch)
    run = generate_query(closed_loop_demo.Demo(), dict(case=['50']))
    assert run['target'] == config['target']
    assert run['target_mode'] == 'varied'
