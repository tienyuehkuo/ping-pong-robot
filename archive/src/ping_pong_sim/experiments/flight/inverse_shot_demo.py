"""Run a generic position/speed/time tradeoff and print its actual errors."""

import json

from ping_pong_sim.planning.inverse_shot import (
    PositionGoal,
    ScalarGoal,
    ShotTarget,
    search_relative_flight,
)


def main():
    # Relative displacement Δp = [1.6, 0.2, -0.2] m from launch origin.
    target = ShotTarget(
        position=PositionGoal([1.6, 0.2, -0.2], 0.02),
        speed=ScalarGoal(7.0, 0.5),
        arrival_time=ScalarGoal(0.30, 0.02),
    )
    result = search_relative_flight(target)
    output = dict(
        status=result.status,
        termination=result.termination,
        evaluations=result.evaluations,
        elapsed_s=result.elapsed_s,
        message=result.message,
    )
    if result.candidate is not None:
        c = result.candidate
        output['candidate'] = dict(
            launch_velocity_m_s=c.launch.velocity.tolist(),
            launch_spin_rad_s=c.launch.spin.tolist(),
            arrival_time_s=c.duration,
            arrival_position_m=c.arrival.position.tolist(),
            cost=c.cost,
            errors=c.errors,
            normalized_errors=c.normalized_errors,
            net_clearance_m=c.net_clearance,
        )
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
