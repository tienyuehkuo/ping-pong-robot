"""Selection and target round-trip contracts for independent-engine replay."""

from ping_pong_sim.scenarios.shot_cases import generate_cases
from ping_pong_sim.evaluation.shot_metrics import plain
from ping_pong_sim.experiments.flight.inverse_shot_world_audit import restore_target, select_rows


def test_target_round_trip_preserves_normalized_directions_and_scales():
    case = generate_cases(1, 123)[0]
    restored = restore_target(plain(case.target))
    assert plain(restored) == plain(case.target)


def test_selection_is_stratified_worst_cost_not_a_success_rate_sample():
    rows = []
    for family in ('reachable_table', 'arbitrary_table', 'partial_table'):
        for budget in (20.0, 200.0):
            for cap in (32, 512):
                for cost in (1.0, 9.0):
                    rows.append(
                        dict(
                            family=family,
                            budget_ms=budget,
                            evaluation_cap=cap,
                            repeat=0,
                            candidate=dict(cost=cost),
                        )
                    )
    rows.extend(
        [
            dict(rows[0], repeat=1, candidate=dict(cost=100.0)),
            dict(rows[0], budget_ms=1.0, candidate=dict(cost=100.0)),
            dict(rows[0], candidate=None),
        ]
    )
    selected = select_rows(dict(rows=rows))
    assert len(selected) == 12
    assert all(row['candidate']['cost'] == 9.0 for row in selected)
    assert len(select_rows(dict(rows=rows), limit=3)) == 3
