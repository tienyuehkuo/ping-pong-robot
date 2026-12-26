import numpy as np

from ping_pong_sim.estimation.bearing_aero import directions
from ping_pong_sim.control.incoming_flight import IncomingFlightDetector
from ping_pong_sim.estimation.multiview_bearing import Observer


def _record(identifier, camera, t, position, *, noise=0.0, missing=False):
    if missing:
        row = None
    else:
        delta = np.asarray(position) - camera.position
        ray = delta / np.linalg.norm(delta)
        local = camera.rotation_to_world.T @ ray
        if noise:
            local += np.array([noise, -noise * 0.4, noise * 0.2])
            local /= np.linalg.norm(local)
        theta = np.arccos(np.clip(-local[2], -1, 1))
        phi = np.arctan2(local[1], local[0])
        row = [theta, phi, t]
    return {
        'id': str(identifier),
        'camera': 'a' if camera is CAM_A else 'b',
        'capture_s': t,
        'available_s': t + 0.01,
        'observation': {'row': row},
    }


CAM_A = Observer([-1.5, -2.0, 1.2])
CAM_B = Observer([1.5, -2.0, 1.5])
CAMERAS = {'a': CAM_A, 'b': CAM_B}


def _position(t, x0, vx, y=0.0, z=1.1):
    return np.array([x0 + vx * t, y, z - 0.5 * 9.81 * t * t])


def _feed(detector, records):
    return [event for record in records if (event := detector.observe(record)) is not None]


def test_detects_incoming_to_positive_and_negative_receiving_halves():
    for side, vx, x0 in [(1, 0.8, -0.8), (-1, -0.8, 0.8)]:
        detector = IncomingFlightDetector(CAMERAS, side)
        assert detector.direction == 0 and not detector.incoming
        events = _feed(
            detector,
            [
                _record(i, CAM_A if i % 2 == 0 else CAM_B, i * 0.025, _position(i * 0.025, x0, vx))
                for i in range(7)
            ],
        )
        assert len(events) == 1
        assert side * events[0]['velocity'][0] > 0.25
        assert detector.direction == (1 if vx > 0 else -1)
        assert detector.incoming
        # Confirmation occurs after the fifth capture; preserve all five
        # available bootstrap rays, rather than shrinking to a four-ray suffix.
        assert len(events[0]['capture_ids']) == 5
        assert events[0]['capture_ids'] == [str(i) for i in range(5)]
        assert events[0]['segment_start_s'] >= 0.0


def test_outgoing_does_not_trigger_and_camera_observed_reversal_rearms_suffix():
    detector = IncomingFlightDetector(CAMERAS, 1, angular_tolerance_rad=0.015)
    records = []
    for i in range(6):
        t = i * 0.025
        records.append(
            _record(f'o{i}', CAM_A if i % 2 == 0 else CAM_B, t, _position(t, -0.25, -0.8))
        )
    assert not _feed(detector, records)
    assert detector.direction == -1 and not detector.incoming
    # Camera-visible direction reversal (truth used only to synthesize the test).
    for i in range(1, 9):
        t = 0.125 + i * 0.025
        records.append(
            _record(f'i{i}', CAM_A if i % 2 == 0 else CAM_B, t, _position(t - 0.125, -0.35, 0.8))
        )
    events = _feed(detector, records[6:])
    assert len(events) == 1
    assert events[0]['velocity'][0] > 0.25
    assert detector.direction == 1 and detector.incoming
    assert events[0]['segment_start_s'] >= 0.125
    assert not ({f'o{i}' for i in range(5)} & set(events[0]['capture_ids']))
    assert detector.observe(_record('i-final', CAM_B, 0.34, _position(0.215, -0.35, 0.8))) is None


def test_ball_cannot_return_before_own_shot_lands():
    def incoming(prefix, start_s):
        times = [start_s + i * 0.025 for i in range(8)]
        return [
            _record(
                f'{prefix}{i}', CAM_A if i % 2 == 0 else CAM_B, t, _position(t - start_s, -0.7, 0.8)
            )
            for i, t in enumerate(times)
        ]

    outgoing = [
        _record(f'o{i}', CAM_A if i % 2 == 0 else CAM_B, i * 0.025, _position(i * 0.025, 0.3, -0.8))
        for i in range(6)
    ]
    lands_s = 0.5
    without_rule = IncomingFlightDetector(CAMERAS, 1)
    assert _feed(without_rule, outgoing + incoming('false', 0.2))

    detector = IncomingFlightDetector(CAMERAS, 1)
    detector.own_shot_lands_s = lands_s
    assert not _feed(detector, outgoing + incoming('false', 0.2))
    assert detector.direction == -1
    events = _feed(detector, incoming('real', 0.6))
    assert len(events) == 1
    assert events[0]['segment_start_s'] >= lands_s


def test_rejects_one_bearing_outlier_and_tolerates_small_noise():
    detector = IncomingFlightDetector(CAMERAS, 1, angular_tolerance_rad=0.035)
    records = []
    for i in range(9):
        t = i * 0.025
        record = _record(
            i, CAM_A if i % 2 == 0 else CAM_B, t, _position(t, -0.7, 0.75), noise=0.0004
        )
        if i == 8:
            row = record['observation']['row']
            record['observation']['row'] = [row[0] + 0.4, row[1] - 0.6, row[2]]
        records.append(record)
    events = _feed(detector, records)
    assert len(events) == 1
    assert events[0]['velocity'][0] > 0.5
    assert '8' not in events[0]['capture_ids']


def test_delayed_out_of_order_rows_and_occlusion_reappearance_keep_capture_history():
    detector = IncomingFlightDetector(CAMERAS, 1)
    records = []
    for i in range(10):
        t = i * 0.025
        records.append(
            _record(
                i, CAM_A if i % 2 == 0 else CAM_B, t, _position(t, -0.8, 0.9), missing=(i in (3, 4))
            )
        )
    # Deliberately deliver later captures first, then the delayed earlier frames.
    delivery = [records[i] for i in (0, 1, 2, 7, 8, 9, 3, 4, 5, 6)]
    events = _feed(detector, delivery)
    assert len(events) == 1
    assert len(detector.history) == 10
    valid = {str(i) for i in (0, 1, 2, 5, 6, 7, 8, 9)}
    assert set(events[0]['capture_ids']) <= valid
    assert events[0]['latest_capture_s'] >= 0.15
    assert all(str(i) in detector.history for i in range(10))


def test_capture_s_is_shared_clock_and_row_timestamp_is_only_fallback():
    cameras = {
        'a': Observer([-1.5, -2.0, 1.2], clock_offset_s=3.0),
        'b': Observer([1.5, -2.0, 1.5], clock_offset_s=-2.0),
    }
    detector = IncomingFlightDetector(cameras, 1)
    records = []
    for i in range(7):
        t = 100.0 + i * 0.025
        record = _record(i, CAM_A if i % 2 == 0 else CAM_B, t, _position(t, -80.0, 0.8))
        # Replace camera identities and make the row's local timestamp an
        # unrelated epoch; pipeline capture_s remains the shared time.
        record['camera'] = 'a' if i % 2 == 0 else 'b'
        record['observation']['row'][2] = t + (50.0 if i % 2 == 0 else -40.0)
        records.append(record)
    events = _feed(detector, records)
    assert len(events) == 1
    assert 100.0 <= events[0]['segment_start_s'] <= events[0]['latest_capture_s'] <= 100.15
    assert events[0]['latest_capture_s'] > 100.0


def test_occluded_frames_do_not_confirm_repeated_old_evidence():
    detector = IncomingFlightDetector(CAMERAS, 1)
    assert not _feed(
        detector,
        [
            _record(i, CAM_A if i % 2 == 0 else CAM_B, i * 0.025, _position(i * 0.025, -0.8, 0.8))
            for i in range(4)
        ],
    )
    for i in range(4, 8):
        assert detector.observe(_record(i, CAM_A, i * 0.025, [0, 0, 0], missing=True)) is None
    assert len(detector.history) == 8
    event = detector.observe(_record(8, CAM_A, 0.2, _position(0.2, -0.8, 0.8)))
    assert event is not None


def test_ambiguous_near_colocated_camera_geometry_abstains():
    a = Observer([-1.5, -2.0, 1.2])
    b = Observer([-1.5 + 1e-6, -2.0, 1.2])
    detector = IncomingFlightDetector({'a': a, 'b': b}, 1, angular_sigma_rad=0.0015)
    records = []
    for i in range(9):
        t = i * 0.004
        record = _record(i, a if i % 2 == 0 else b, t, _position(t, -0.8, 0.8))
        record['camera'] = 'a' if i % 2 == 0 else 'b'
        records.append(record)
    assert not _feed(detector, records)
    assert not detector.incoming
