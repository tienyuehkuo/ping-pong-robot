"""Run one native Gazebo bounce check and reset the application afterward.

Usage: python -m ping_pong_sim.experiments.gazebo_physics_acceptance
"""

import argparse
import json
import math
import time
from urllib.request import Request, urlopen


class PhysicsAcceptanceFailure(RuntimeError):
    pass


def run_acceptance(request, *, timeout_s=60.0, now=time.monotonic, wait=time.sleep):
    """POST exactly one physics check, poll its status, then always reset."""
    if isinstance(timeout_s, bool) or not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError('positive timeout required')
    deadline = now() + timeout_s
    try:
        launched = request('physics-check', {'clearance_m': 0.3})
        trial = launched.get('trial') if isinstance(launched, dict) else None
        while now() < deadline:
            state = request('status')
            result = state.get('physics_check') if isinstance(state, dict) else None
            if trial is not None and isinstance(result, dict) and result.get('trial') != trial:
                wait(min(0.1, max(0.0, deadline - now())))
                continue
            if isinstance(result, dict) and result.get('phase') in ('finished', 'failed'):
                if result.get('passed') is True and result.get('phase') == 'finished':
                    return dict(
                        passed=True, scope='native_gazebo_ball_table_bounce', evidence=result
                    )
                raise PhysicsAcceptanceFailure(f'physics check failed: {result}')
            wait(min(0.1, max(0.0, deadline - now())))
        raise PhysicsAcceptanceFailure(
            f'physics check timeout; latest status: {locals().get("result")}'
        )
    finally:
        request('reset', {})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8081')
    parser.add_argument('--timeout', type=float, default=60.0)
    args = parser.parse_args()

    def request(path, payload=None):
        data = None if payload is None else json.dumps(payload, allow_nan=False).encode()
        req = Request(
            args.url.rstrip('/') + '/api/' + path,
            data=data,
            headers={'Content-Type': 'application/json'},
        )
        with urlopen(req, timeout=3) as response:
            return json.load(response)

    try:
        report = run_acceptance(request, timeout_s=args.timeout)
    except Exception as exc:
        print(json.dumps(dict(passed=False, error=f'{type(exc).__name__}: {exc}'), allow_nan=False))
        return 1
    print(json.dumps(report, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
