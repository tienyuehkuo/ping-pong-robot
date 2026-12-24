"""Fail-closed runtime acceptance for the live Gazebo rally HTTP application.

Run inside the Gazebo container. A motion pass establishes clock, cameras and
measured joint motion only. Use --rally for the separate physical rally gate.
This tool commands one bounded diagnostic and, optionally, one rally; it never
selects another seed or retries a failed physical outcome.
"""

import argparse
import json
import math
from time import monotonic, sleep
from urllib.request import Request, urlopen


SIDES = ('1', '-1')
CAMERAS = tuple(f'{side}:{camera}' for side in SIDES for camera in range(2))


class AcceptanceFailure(RuntimeError):
    """The available runtime evidence did not meet an acceptance gate."""


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def runtime_snapshot(state):
    """Validate and copy the evidence needed for motion acceptance."""
    clock = state.get('clock', {})
    now = clock.get('time_s')
    if not clock.get('connected') or clock.get('paused') is not False or not _finite(now):
        raise AcceptanceFailure('simulator clock unavailable, disconnected or paused')
    joints, joint_times = {}, {}
    for side in SIDES:
        feedback = (state.get('arms', {}).get(side) or {}).get('feedback') or {}
        captured, positions = feedback.get('time_s'), feedback.get('positions')
        if not _finite(captured) or not -0.02 <= now - captured <= 0.25:
            raise AcceptanceFailure(f'arm {side}: missing, future or stale feedback')
        if not isinstance(positions, (list, tuple)) or len(positions) != 6:
            raise AcceptanceFailure(f'arm {side}: six measured joint positions required')
        if not all(_finite(value) for value in positions):
            raise AcceptanceFailure(f'arm {side}: nonfinite measured joint position')
        joints[side], joint_times[side] = list(positions), captured
    cameras = {}
    for name in CAMERAS:
        camera = state.get('cameras', {}).get(name) or {}
        captured, count = camera.get('capture_s'), camera.get('frames')
        if not _finite(captured) or not _finite(count) or count < 1:
            raise AcceptanceFailure(f'camera {name}: missing capture evidence')
        cameras[name] = dict(capture_s=captured, frames=count)
    return dict(time_s=now, joints=joints, joint_times=joint_times, cameras=cameras)


def motion_progress(initial, current, peak_delta):
    """Track measured motion, not publication acknowledgements or point progress."""
    for side in SIDES:
        delta = max(
            abs(a - b)
            for a, b in zip(current['joints'][side], initial['joints'][side], strict=True)
        )
        peak_delta[side] = max(peak_delta[side], delta)
    return dict(
        clock_advanced=current['time_s'] >= initial['time_s'] + 0.05,
        both_joint_streams_advanced=all(
            current['joint_times'][side] > initial['joint_times'][side] for side in SIDES
        ),
        both_arms_moved=all(peak_delta[side] >= 0.005 for side in SIDES),
        all_cameras_advanced=all(
            current['cameras'][name]['capture_s'] > initial['cameras'][name]['capture_s']
            and current['cameras'][name]['frames'] > initial['cameras'][name]['frames']
            for name in CAMERAS
        ),
    )


def rally_progress(state):
    """The unchanged physical count gate; commands are not physical hits."""
    evaluation = state.get('evaluation', {})
    required = dict(alternating_hits=4, legal_receives=4, opponent_table_landings=3)
    checks = {}
    for name, minimum in required.items():
        value = evaluation.get(name)
        checks[name] = _finite(value) and value >= minimum
    checks['both_peers_processed_frames'] = all(
        _finite(value := (state.get('peers', {}).get(side) or {}).get('processed_frames'))
        and value > 0
        for side in SIDES
    )
    return checks


def run_acceptance(
    get_status, post, *, timeout_s=60.0, rally=False, seed=0, now=monotonic, wait=sleep
):
    """Bound one diagnostic and optional rally by an overall wall timeout."""
    if not _finite(timeout_s) or timeout_s <= 0:
        raise ValueError('positive finite timeout required')
    deadline = now() + timeout_s
    last_error = 'no status received'
    initial = None
    while now() < deadline:
        try:
            initial = runtime_snapshot(get_status())
            break
        except AcceptanceFailure as exc:
            last_error = str(exc)
        wait(min(0.1, max(0.0, deadline - now())))
    if initial is None:
        raise AcceptanceFailure(f'readiness timeout: {last_error}')
    peak_delta = {side: 0.0 for side in SIDES}
    checks = {}
    try:
        post('robot-check', {})
        while now() < deadline:
            state = get_status()
            try:
                current = runtime_snapshot(state)
                if current['time_s'] < initial['time_s']:
                    raise AcceptanceFailure('simulation clock reset during diagnostic')
                checks = motion_progress(initial, current, peak_delta)
                if all(checks.values()):
                    break
            except AcceptanceFailure as exc:
                last_error = str(exc)
            wait(min(0.05, max(0.0, deadline - now())))
        if not checks or not all(checks.values()):
            raise AcceptanceFailure(f'motion timeout: {checks}; last readiness: {last_error}')
        report = dict(
            passed=True,
            scope='live_pipeline_and_measured_arm_motion',
            checks=checks,
            peak_joint_change_rad=peak_delta,
            physical_rally_verified=False,
        )
        if rally:
            post('launch', dict(seed=seed))
            physical = {}
            while now() < deadline:
                state = get_status()
                runtime_snapshot(state)
                physical = rally_progress(state)
                if all(physical.values()):
                    report.update(
                        scope='physical_rally_count_gate',
                        physical_rally_verified=True,
                        rally_checks=physical,
                    )
                    break
                wait(min(0.1, max(0.0, deadline - now())))
            if not report['physical_rally_verified']:
                raise AcceptanceFailure(f'physical rally gate unmet: {physical}')
        return report
    finally:
        # Leave no diagnostic or rally command active, including on timeout.
        post('reset', {})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8081')
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--rally', action='store_true')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()

    def request(path, payload=None):
        body = None if payload is None else json.dumps(payload, allow_nan=False).encode()
        query = Request(
            args.url.rstrip('/') + '/api/' + path,
            data=body,
            headers={'Content-Type': 'application/json'},
        )
        with urlopen(query, timeout=3) as response:
            return json.load(response)

    try:
        report = run_acceptance(
            lambda: request('status'),
            request,
            timeout_s=args.timeout,
            rally=args.rally,
            seed=args.seed,
        )
    except Exception as exc:
        print(
            json.dumps(
                dict(
                    passed=False,
                    error=f'{type(exc).__name__}: {exc}',
                    physical_rally_verified=False,
                ),
                allow_nan=False,
            )
        )
        return 1
    print(json.dumps(report, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
