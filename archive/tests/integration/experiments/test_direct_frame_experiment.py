"""Exercise all six plans, reference config adaptation, and one-way evaluation."""

from ping_pong_sim.experiments.flight import compare_direct_frames as experiment


def test_three_way_experiment_plans_before_any_execution(monkeypatch):
    calls = []
    original_load = experiment.load_reference
    original_search = experiment.current.search_direct_contact

    def load(revision):
        old, commit = original_load(revision)
        real = old.search_direct_contact

        def search(*args, **kwargs):
            calls.append('old_plan')
            return real(*args, **kwargs)

        old.search_direct_contact = search
        return old, commit

    def search(*args, **kwargs):
        calls.append('new_plan')
        return original_search(*args, **kwargs)

    def execute(*args, **kwargs):
        # Old plan + new canonical-impulse wrapper/old core + new yaw,
        # repeated for both contact laws: eight calls total.
        assert sum('plan' in c for c in calls) == 8
        calls.append('execution')
        return {'contact_count': 1}

    monkeypatch.setattr(experiment, 'load_reference', load)
    monkeypatch.setattr(experiment.current, 'search_direct_contact', search)
    monkeypatch.setattr(experiment, 'execute', execute)
    monkeypatch.setattr(
        experiment, 'metrics', lambda clip, goal: {'clean_return': False, 'within10': False}
    )
    result = experiment.run([0], '92a4751', 3, trace=True)
    assert len(result['rows']) == 6
    assert all(row['evaluations'] <= 3 for row in result['rows'])
    assert all(row['convergence'] for row in result['rows'])
    assert calls.count('execution') == 6
    assert experiment.current._search_local_contact.__name__ == '_search_local_contact'
