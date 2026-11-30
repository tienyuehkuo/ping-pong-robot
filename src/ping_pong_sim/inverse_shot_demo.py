"""Run a generic position/speed/time tradeoff and print its actual errors."""
import json

from .inverse_shot import PositionGoal, ScalarGoal, ShotTarget, search_shot


def main():
    target = ShotTarget(position=PositionGoal([.8, .2, 1.0], .02),
                        speed=ScalarGoal(7., .5),
                        arrival_time=ScalarGoal(.30, .02))
    result = search_shot([-.8, 0., 1.2], target)
    output = dict(status=result.status, termination=result.termination,
                  evaluations=result.evaluations, elapsed_s=result.elapsed_s,
                  message=result.message)
    if result.candidate is not None:
        c = result.candidate
        output["candidate"] = dict(
            launch_velocity_m_s=c.launch.velocity.tolist(),
            launch_spin_rad_s=c.launch.spin.tolist(),
            arrival_time_s=c.duration, arrival_position_m=c.arrival.position.tolist(),
            cost=c.cost, errors=c.errors, normalized_errors=c.normalized_errors,
            net_clearance_m=c.net_clearance)
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
