import gzip
import json
from pathlib import Path

import numpy as np
import pytest
from ping_pong_sim.experiments.solver_flight_replay import load_pair, DEFAULT_TRACE

FIXTURE = Path(__file__).parent / 'fixtures' / 'saved-flight-candidates.json'


def test_bundled_dataset_has_all_original_case_pairs():
    with gzip.open(DEFAULT_TRACE, 'rt') as stream:
        rows = [json.loads(line) for line in stream]
    assert len(rows) == 2000
    keys = {(r['seed'], r['index'], r['mode']) for r in rows}
    assert keys == {
        (s, i, m)
        for s in range(20261203, 20261208)
        for i in range(200)
        for m in ('finite_difference', 'backprop')
    }
    for index in (0, 199):
        assert len(load_pair(DEFAULT_TRACE, 20261207, index)) == 2


def saved_trace(tmp_path, rows=None):
    rows = json.loads(FIXTURE.read_text()) if rows is None else rows
    path = tmp_path / 'traces.jsonl.gz'
    with gzip.open(path, 'wt') as stream:
        for row in rows:
            stream.write(json.dumps(row) + '\n')
    return path


@pytest.mark.parametrize('index', [0, 4])
def test_exact_saved_candidates_reproduce_recorded_loss(tmp_path, index):
    pair = load_pair(saved_trace(tmp_path), 20261203, index)
    assert set(pair) == {'finite_difference', 'backprop'}
    for result in pair.values():
        assert len(result['path']) == 121
        assert len(result['launch']) == 9
        assert result['recovered_cost'] == pytest.approx(result['cost'], rel=1e-5, abs=1e-12)
        np.testing.assert_allclose(result['path'][0], result['launch'][:3])


def test_later_nonincumbent_probe_is_not_used(tmp_path):
    rows = json.loads(FIXTURE.read_text())
    for row in rows:
        later = dict(row['trace'][0], x=[0, 0, 0, 0, 0, 0, 0.5])
        row['trace'].append(later)
    pair = load_pair(saved_trace(tmp_path, rows), 20261203, 0)
    assert all(np.linalg.norm(row['launch'][3:6]) > 1 for row in pair.values())


def test_inconsistent_recorded_cost_is_rejected(tmp_path):
    rows = json.loads(FIXTURE.read_text())
    rows[0]['final_cost'] += 1
    with pytest.raises(ValueError, match='recorded final cost'):
        load_pair(saved_trace(tmp_path, rows), 20261203, 0)


def test_missing_pair_is_rejected(tmp_path):
    rows = json.loads(FIXTURE.read_text())[:1]
    with pytest.raises(ValueError, match='Expected both modes'):
        load_pair(saved_trace(tmp_path, rows), 20261203, 0)
