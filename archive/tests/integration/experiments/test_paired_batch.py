"""Metric semantics and explicit paired-scenario regression checks."""

import ping_pong_sim.evaluation.contact_metrics as contact_metrics

from pathlib import Path
import numpy as np
import pytest

from ping_pong_sim.experiments.contact import run_paired_batch as paired


def clip(events=(), hit=True):
    return dict(
        contact_time=0 if hit else None,
        environment_contacts=list(events),
        outgoing=object() if hit else None,
        times=np.array([-0.05, 1.5]),
    )


def table(t=0.4, x=-0.5):
    return dict(object='table', time=t, position=[x, 0, 0.78])


def test_clean_landing_and_net_ordering():
    goal = paired.scenario(0)[0][1]
    result = contact_metrics.metrics(clip([table()]), goal)
    assert result['clean_return'] and result['hit']
    assert not contact_metrics.metrics(clip([dict(object='net', time=0.2), table()]), goal)[
        'clean_return'
    ]
    assert contact_metrics.metrics(clip([table(), dict(object='net', time=0.8)]), goal)[
        'clean_return'
    ]
    assert not contact_metrics.metrics(clip([table(x=0.5)]), goal)['clean_return']
    assert not contact_metrics.metrics(clip([table(t=-0.01), table()]), goal)['clean_return']
    assert not contact_metrics.metrics(clip(), goal)['clean_return']
    assert not contact_metrics.metrics(clip([table()], hit=False), goal)['clean_return']


def test_exception_retained_in_denominator():
    result = paired.summarize([dict(trial=0, error='failed')])
    assert result['n'] == result['exceptions'] == 1
    assert result['solvers']['direct']['hit'] == dict(count=0, denominator=1)
    assert result['paired']['n'] == 0


def test_explicit_comparison_preserves_original_target():
    sc, meta = paired.scenario(0)
    case = paired.make_comparison(
        seed=meta['seed'] % 2147483647,
        mode='arbitrary',
        scenario=sc,
        lead=0.05,
        follow=1.5,
        time_bounds=(0.05, 1.0),
        budget=20,
    )
    shared = case['report']['shared']
    for key in ('position', 'velocity', 'spin'):
        np.testing.assert_array_equal(shared['requested'][key], getattr(sc[1], key))
    for name, c in case['cases'].items():
        assert c['interaction']['times'][-1] >= 1.5
        np.testing.assert_allclose(c['interaction']['positions'][0], sc[0].position)
    assert shared['time_bounds'] == [0.05, 1.0]


def test_short_observation_rejected():
    with pytest.raises(ValueError, match='horizon'):
        paired.make_comparison(scenario=paired.scenario(0)[0], follow=0.01)
