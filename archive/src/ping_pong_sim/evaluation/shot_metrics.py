"""Pure audit serialization, independent replay checks and result summaries."""

from ping_pong_sim.scenarios.shot_cases import MODEL, NAMES
from collections import Counter, defaultdict
from dataclasses import fields
import math
import numpy as np
from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.planning.inverse_shot import score_state


def plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if hasattr(value, '__dataclass_fields__'):
        return {field.name: plain(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


def distribution(values):
    values = np.asarray([v for v in values if v is not None and math.isfinite(v)], dtype=float)
    if not len(values):
        return dict(count=0, min=None, median=None, p90=None, p95=None, p99=None, max=None)
    quantiles = np.quantile(values, [0, 0.5, 0.9, 0.95, 0.99, 1])
    return dict(
        zip(('min', 'median', 'p90', 'p95', 'p99', 'max'), map(float, quantiles)), count=len(values)
    )


def summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[(row['family'], row['budget_ms'], row['evaluation_cap'])].append(row)
    output = []
    for (family, budget, cap), group in sorted(groups.items()):
        candidates = [r for r in group if r.get('candidate') is not None]
        n = len(group)
        entry = dict(
            family=family,
            budget_ms=budget,
            evaluation_cap=cap,
            trials=n,
            statuses=dict(Counter(r['status'] for r in group)),
            terminations=dict(Counter(r['termination'] for r in group)),
            latency_ms=distribution(r['elapsed_ms'] for r in group),
            overrun_ms=distribution(max(0, r['elapsed_ms'] - budget) for r in group),
            overrun_count=sum(r['elapsed_ms'] > budget for r in group),
            candidates=len(candidates),
            zero_completed_starts=sum(r['starts_completed'] == 0 for r in group),
            evaluations=distribution(r['evaluations'] for r in group),
            within_every_scale_count=sum(r['candidate']['within_every_scale'] for r in candidates),
            improved_over_seed_count=sum(r.get('improved_over_seed', False) for r in group),
            invariant_failures=sum(bool(r.get('problems')) for r in group),
            exceptions=sum(r['status'] == 'exception' for r in group),
            per_objective_abs_normalized={},
        )
        for name in NAMES:
            entry['per_objective_abs_normalized'][name] = distribution(
                abs(r['candidate']['normalized_errors'][name])
                for r in candidates
                if name in r['candidate']['normalized_errors']
            )
        entry['cost'] = distribution(r['candidate']['cost'] for r in candidates)
        output.append(entry)
    return output


def check_candidate(result, case, config, replay=True):
    c = result.candidate
    problems, checks = [], {}
    if result.evaluations > config.max_evaluations:
        problems.append('evaluation_cap_exceeded')
    if c is None:
        if result.status == 'target_met':
            problems.append('success_without_candidate')
        return problems, checks
    if np.linalg.norm(c.launch.velocity) > config.max_speed + 1e-6:
        problems.append('launch_speed_bound')
    if np.linalg.norm(c.launch.spin) > config.max_spin + 1e-4:
        problems.append('launch_spin_bound')
    if not config.time_bounds[0] - 1e-9 <= c.duration <= config.time_bounds[1] + 1e-9:
        problems.append('duration_bound')
    if not np.array_equal(c.launch.position, case.position):
        problems.append('changed_launch_position')
    cost, errors, normalized = score_state(c.arrival, c.duration, case.target)
    if not math.isfinite(c.cost) or not math.isclose(cost, c.cost, rel_tol=1e-9, abs_tol=1e-9):
        problems.append('reported_cost_mismatch')
    if abs(c.arrival.time - c.duration) > 1e-9:
        problems.append('arrival_time_mismatch')
    if result.status == 'target_met' and not all(
        getattr(case.target, name).tolerance is not None
        and abs(error) <= getattr(case.target, name).tolerance
        for name, error in errors.items()
    ):
        problems.append('false_target_met')
    if replay:
        finer = predict_states(c.launch, [c.duration], aerodynamics=MODEL, dt=0.00025)[0]
        checks['position_difference_m'] = float(np.linalg.norm(finer.position - c.arrival.position))
        checks['velocity_difference_m_s'] = float(
            np.linalg.norm(finer.velocity - c.arrival.velocity)
        )
        checks['spin_difference_rad_s'] = float(np.linalg.norm(finer.spin - c.arrival.spin))
        checks['finer_cost'] = score_state(finer, c.duration, case.target)[0]
        if checks['position_difference_m'] > 1e-4 or checks['velocity_difference_m_s'] > 1e-3:
            problems.append('finer_replay_disagreement')
    return problems, checks
