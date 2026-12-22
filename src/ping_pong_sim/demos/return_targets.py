"""Reproducible requested targets, independent of observations and world outcomes."""

from ping_pong_sim.scenarios.return_targets import scenario_target

from ping_pong_sim.planning.return_planning import ReturnTarget


def query_target(query, seed, case, config):
    # Existing explicit-coordinate API calls retain their fixed-target meaning.
    explicit = any('target_' + key in query for key in ReturnTarget.__dataclass_fields__)
    mode = query.get('target_mode', ['fixed' if explicit else 'varied'])[0]
    if mode not in ('varied', 'fixed'):
        raise ValueError('target_mode must be varied or fixed')
    if mode == 'varied':
        return mode, scenario_target(seed, case, config.receiving_side)
    return mode, ReturnTarget(
        **{
            key: float(query['target_' + key][0])
            for key in ReturnTarget.__dataclass_fields__
            if 'target_' + key in query
        }
    )
