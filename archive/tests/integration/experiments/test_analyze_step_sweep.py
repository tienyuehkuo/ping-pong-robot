import json
import pytest
from ping_pong_sim.experiments.flight.analyze_step_sweep import aggregate
from test_analyze_fixed_steps import fixture_shards
from ping_pong_sim.experiments.flight.progressive_study import FIXED_DT


def prepare(root):
    fixture_shards(root)
    for path in root.glob('shard-*/protocol.json'):
        p = json.loads(path.read_text())
        p.update(runner_sha256='same', fixed_dt=FIXED_DT, variants={k: [] for k in FIXED_DT})
        path.write_text(json.dumps(p))


def test_failure_denominators_and_marginal_gains(tmp_path):
    prepare(tmp_path)
    (tmp_path / 'shard-0.log').write_text('worker log')
    s = aggregate(tmp_path, 20)
    assert s['fixed_16ms']['hits'] == 16 and s['fixed_16ms']['n'] == 18
    assert s['fixed_16ms']['paired_latency_reduction_vs_previous_pct'] == 0
    assert s['fixed_16ms']['tight_10x'] == dict(n=8, hits=6)
    assert s['fixed_4ms']['speedup_ci95'] == [1.0, 1.0]
    assert (tmp_path / 'diminishing-gains.png').exists()


def test_refuse_duplicate_target_rows(tmp_path):
    prepare(tmp_path)
    path = tmp_path / 'shard-0' / 'rows.jsonl'
    rows = path.read_text().splitlines()
    rows[1] = rows[0]
    path.write_text(chr(10).join(rows) + chr(10))
    with pytest.raises(AssertionError):
        aggregate(tmp_path, 20)
