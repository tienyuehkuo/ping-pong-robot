from copy import deepcopy
from ping_pong_sim.experiments.bearing.bearing_adaptive_study import CONDITIONS, select_speed


def fixture_rows():
    rows = []
    for w, n, noise in CONDITIONS:
        for method, ms in [('rk4', 100), ('fast', 20)]:
            rows.append(
                dict(
                    window_s=w,
                    count=n,
                    noise_rad=noise,
                    method=method,
                    within_10cm=20,
                    statuses={'ok': 30},
                    future_error_m_returned={'p95': 0.2},
                    fit_ms={'median': ms},
                )
            )
    return rows


def test_select_fast_only_after_all_condition_gates():
    variants = {'rk4': {}, 'fast': {'cache_trajectory': True}}
    original = fixture_rows()
    assert select_speed(original, variants)['method'] == 'fast'
    for field, value in [
        ('within_10cm', 19),
        ('statuses', {'failed': 1}),
        ('future_error_m_returned', {'p95': 0.23}),
    ]:
        rows = deepcopy(original)
        rows[-1][field] = value
        assert select_speed(rows, variants)['method'] == 'rk4'


def test_selection_tie_uses_declared_order():
    rows = fixture_rows()
    for row in rows:
        row['fit_ms']['median'] = 100
    assert select_speed(rows, {'rk4': {}, 'fast': {}})['method'] == 'rk4'
