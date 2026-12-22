import json
import pytest
from ping_pong_sim.experiments.flight.analyze_fixed_steps import aggregate
from ping_pong_sim.experiments.flight.progressive_study import FIXED_DT


def fixture_shards(root):
    for shard in range(2):
        folder = root / f'shard-{shard}'
        folder.mkdir()
        (folder / 'protocol.json').write_text(
            json.dumps(dict(seed=100 + shard, count=10, solver_sha256='same'))
        )
        rows = []
        for index in range(10):
            for name in FIXED_DT:
                hit = index != 8 and not (index == 5 and name == 'fixed_16ms')
                rows.append(
                    dict(
                        index=index,
                        seed=100 + shard,
                        variant=name,
                        kind='conflicting' if index == 8 else 'placement',
                        subtype='regular',
                        tolerance_profile='nominal' if index < 5 else 'tight_10x',
                        elapsed_ms=20.0,
                        independent_met=hit,
                        configured_met=hit,
                        termination='target_met' if hit else 'finished',
                        normalized_errors={'position': 0.5 if hit else 2.0},
                        numerical_disagreement={'position': 0.01},
                        evaluations=5,
                        trace=[dict(event='evaluation', x=[1, 2], iteration=0)],
                    )
                )
        (folder / 'rows.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))


def test_aggregate_preserves_failure_denominators_and_profiles(tmp_path):
    fixture_shards(tmp_path)
    result = aggregate(tmp_path, 20)
    assert result['runs'] == 60 and result['targets'] == 20
    assert result['profiles']['all']['fixed_16ms']['hits'] == 16
    assert result['profiles']['all']['fixed_16ms']['n'] == 18
    assert result['profiles']['tight_10x']['fixed_16ms']['baseline_only'] == 2
    assert result['profiles']['nominal']['fixed_16ms']['hits'] == 10
    assert result['conflicting_hits']['fixed_16ms'] == 0
    assert len(json.loads((tmp_path / 'failures.json').read_text())) == 2


def test_reject_incomplete_shard_before_analysis(tmp_path):
    fixture_shards(tmp_path)
    file = tmp_path / 'shard-0' / 'rows.jsonl'
    file.write_text(file.read_text().splitlines()[0] + '\n')
    with pytest.raises(AssertionError, match='incomplete shard'):
        aggregate(tmp_path, 20)


def test_reject_mismatched_initial_guesses(tmp_path):
    fixture_shards(tmp_path)
    file = tmp_path / 'shard-0' / 'rows.jsonl'
    rows = [json.loads(l) for l in file.read_text().splitlines()]
    rows[0]['trace'][0]['x'] = [9, 9]
    file.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    with pytest.raises(AssertionError):
        aggregate(tmp_path, 20)
