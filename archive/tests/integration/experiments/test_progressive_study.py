import json
import numpy as np
import pytest
from ping_pong_sim.experiments.flight import progressive_study as study


def test_common_start_ignores_witness_velocity_spin():
    launch, target, _ = study.make_case(20261214, 4)
    first = study.common_start(launch, target)
    other = type(launch)(launch.position, [-12, 4, 7], [100, 20, 40])
    second = study.common_start(other, target)
    np.testing.assert_array_equal(first.launch.velocity, second.launch.velocity)
    np.testing.assert_array_equal(first.launch.spin, second.launch.spin)
    assert np.linalg.norm(first.launch.velocity) <= study.CONFIG.max_speed + 1e-10


def test_analysis_keeps_failures_and_separates_conflicting(tmp_path):
    rows = []
    for name in study.VARIANTS:
        for index, kind, hit, latency in [
            (0, 'placement', True, 20.0),
            (1, 'full_state', False, 2000.0),
            (2, 'conflicting', False, 2.0),
        ]:
            rows.append(
                dict(
                    index=index,
                    kind=kind,
                    variant=name,
                    elapsed_ms=latency,
                    independent_met=hit,
                    configured_met=hit,
                    evaluations=10,
                )
            )
    (tmp_path / 'rows.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    results = study.analyze(tmp_path)
    for s in results.values():
        assert s['n'] == 2 and s['hits'] == 1 and s['hit_by_frame'] == 1
        assert s['median_ms'] == 1010 and s['paired_median_speedup'] == 1
        assert s['conflicting_hits'] == 0
    assert (tmp_path / 'overview.png').exists()


def test_existing_rows_preserve_protocol(tmp_path):
    (tmp_path / 'rows.jsonl').write_text('original rows')
    (tmp_path / 'protocol.json').write_text('original protocol')
    with pytest.raises(FileExistsError):
        study.run(tmp_path, 10)
    assert (tmp_path / 'protocol.json').read_text() == 'original protocol'
    assert (tmp_path / 'rows.jsonl').read_text() == 'original rows'


@pytest.mark.parametrize('steps', [[], [8, 16], [4, 4], [4, 1], [4, float('nan')]])
def test_custom_steps_validate_before_writing(tmp_path, steps):
    with pytest.raises(ValueError):
        study.run(tmp_path, 10, steps_ms=steps)
    assert not (tmp_path / 'protocol.json').exists()


def test_extended_analysis_supports_eight_variants(tmp_path):
    variants = {f'fixed_{v}ms': () for v in (4, 8, 16, 32, 64, 128, 256, 512)}
    rows = [
        dict(
            index=0,
            kind='placement',
            variant=name,
            elapsed_ms=20.0,
            independent_met=True,
            configured_met=True,
            evaluations=10,
        )
        for name in variants
    ]
    (tmp_path / 'rows.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    assert len(study.analyze(tmp_path, variants)) == 8
