import copy
import numpy as np
import pytest
from ping_pong_sim.experiments.arms.arm_requirements import summarize
from ping_pong_sim.control.return_policy import stroke_state


def recording(side=1):
    normal = [-side, 0.0, 0.0]
    point = [side * 1.4, side * 0.2, 0.3]
    plan = dict(normal=normal, surface_velocity=[-side * 3.0, 0.0, 0.0], deadline_s=0.5)
    update = dict(id='plan', effective_s=0.4, aware_point=point, result=dict(return_plan=plan))
    return dict(
        legs=[
            dict(
                side=side,
                origin_s=0.0,
                incoming_detection=dict(available_s=0.1),
                commitment=dict(update_id='plan', cutoff_s=0.46),
                updates=[update],
            )
        ]
    )


def test_geometry_timing_and_analytic_motion_without_mutating_recording():
    batch = recording()
    before = copy.deepcopy(batch)
    report = summarize(batch)
    row = report['records'][0]
    assert batch == before
    assert row['racket_centre_local_m'] == pytest.approx([1.428, 0.2, 0.3])
    assert row['contact_speed_m_s'] == 3.0
    assert row['prescribed_activation_speed_m_s'] == pytest.approx(9.0)
    assert row['prescribed_peak_acceleration_m_s2'] == pytest.approx(300.0)
    assert row['prescribed_jerk_m_s3'] == pytest.approx(7500.0)
    assert row['final_effective_plan_lead_s'] == pytest.approx(0.1)
    assert row['stop_distance_from_contact_m'] == pytest.approx(0.09)
    plan = batch['legs'][0]['updates'][0]['result']['return_plan']
    h = 1e-5
    t = 0.48
    _, v0 = stroke_state(plan, [1.4, 0.2, 0.3], t - h, 0.46)
    _, v1 = stroke_state(plan, [1.4, 0.2, 0.3], t + h, 0.46)
    assert np.linalg.norm((v1 - v0) / (2 * h)) == pytest.approx(150.0)


def test_mirrored_peers_have_identical_side_frame_demands():
    a = summarize(recording(1))['records'][0]
    b = summarize(recording(-1))['records'][0]
    for key in ('racket_centre_local_m', 'face_normal_local', 'contact_velocity_local_m_s'):
        assert a[key] == b[key]


def test_empty_and_invalid_demands_are_not_fabricated():
    assert summarize(dict(legs=[]))['envelope']['contact_speed_m_s'] is None
    with pytest.raises(ValueError):
        summarize(recording(), acceleration_m_s2=0.0)
    batch = recording()
    batch['legs'][0]['updates'][0]['result']['return_plan']['normal'] = [2, 0, 0]
    with pytest.raises(ValueError):
        summarize(batch)


def test_curated_pilot_summary_is_reproducible():
    import json
    from pathlib import Path

    root = Path(__file__).resolve().parents[3]
    batch = json.loads((root / 'docs/reports/arm-design-pilot-input.json').read_text())
    expected = json.loads((root / 'docs/reports/arm-design-pilot-summary.json').read_text())
    expected.pop('source')
    assert summarize(batch) == expected
