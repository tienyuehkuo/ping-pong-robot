import json
import numpy as np
import pytest
from ping_pong_sim.experiments.bearing import multiview_bearing_study as study


def test_30hz_default_and_failures_remain_in_denominator(tmp_path, monkeypatch):
    counts = []

    def fail(streams, observers, **kwargs):
        counts.append(list(map(len, streams)))
        raise ValueError('injected fit failure')

    monkeypatch.setattr(study, 'estimate', fail)
    out = tmp_path / 'study'
    study.run(out, cases=1)
    meta = json.loads((out / 'meta.json').read_text())
    rows = [json.loads(s) for s in (out / 'metrics.jsonl').read_text().splitlines()]
    summary = json.loads((out / 'summary.json').read_text())
    assert meta['rates_hz'] == [30.0, 30.0]
    assert len(counts) == len(rows) == 3
    assert all(r['status'] == 'failed' for r in rows)
    assert all(s['n'] == 1 and s['within_10cm'] == 0 for s in summary)
    # No more than four possible captures per source over the first 100 ms.
    assert max(counts[0]) <= 4


@pytest.mark.parametrize('rates', [(0.0, 30.0), (30.0, float('nan')), (30.0,)])
def test_invalid_camera_rates_rejected(tmp_path, rates):
    with pytest.raises(ValueError, match='rates'):
        study.run(tmp_path / 'bad', rates_hz=rates)
