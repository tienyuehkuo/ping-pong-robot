"""RGB/command adapter for two autonomous peers; no contact-driven control flow."""

import heapq
import random

from ping_pong_sim.control.autonomous_return import AutonomousReturnPeer
from ping_pong_sim.demos.arm_gallery import add_parts
from ping_pong_sim.simulation.table_scene import capture_schedule


def run_autonomous_world(
    world,
    renderer,
    config,
    peer_factory=AutonomousReturnPeer,
    *,
    progress=None,
    film=None,
    arms=None,
):
    """Run both controllers in one world. Their cameras see `arms`, if there are any."""
    seed, case = config['seed'], config['case']
    duration = float(config.get('rally_duration_s', 6.0))
    if not 2 <= duration <= 30:
        raise ValueError('rally_duration_s must be 2..30')
    budget = int(config.get('rally_turns', 8))
    if not 1 <= budget <= 24:
        raise ValueError('rally_turns must be 1..24')
    from ping_pong_sim.control.timing_config import TimingConfig

    timing = TimingConfig(**config['timing'])
    events, accepted, rejected = [], [], []
    preparations, preparation_rejections = [], []
    preparing = {}
    serial = 0

    def post(when, priority, callback):
        nonlocal serial
        serial += 1
        heapq.heappush(events, (when, priority, serial, callback))

    now = 0.0

    def command_sink(command):
        # A user recording budget limits execution, never activates the opponent.
        if now > duration or len(accepted) >= budget:
            rejected.append(dict(side=command['side'], time_s=now, reason='recording_budget'))
            return
        if abs(now - command['origin_s'] - command['cutoff_s']) > 1e-7:
            raise ValueError('cannot execute a retrospective command')
        world.advance(now)
        world.install(command['side'], command['update'], command['cutoff_s'], command['origin_s'])
        preparing.pop(command['side'], None)
        accepted.append(
            dict(
                side=command['side'],
                time_s=now,
                hit_time_s=command['origin_s']
                + command['update']['result']['return_plan']['deadline_s'],
            )
        )

    def preparation_sink(command):
        if abs(now - command['time_s']) > 1e-7:
            raise ValueError('cannot execute a retrospective preparation')
        if now > duration or (command['kind'] == 'prepare' and len(accepted) >= budget):
            preparation_rejections.append(
                dict(side=command['side'], time_s=now, reason='recording_budget')
            )
            return
        if command['kind'] == 'cancel_preparation' and preparing.get(command['side']) != (
            command['segment'],
            command['update_id'],
        ):
            preparation_rejections.append(
                dict(side=command['side'], time_s=now, reason='superseded_cancellation')
            )
            return
        world.advance(now)
        if command['kind'] == 'prepare':
            result = world.prepare(command['side'], command['update'], now, command['origin_s'])
        elif command['kind'] == 'cancel_preparation':
            result = world.cancel_preparation(command['side'], now)
        else:
            raise ValueError('unknown preparation command')
        entry = dict(
            side=command['side'], time_s=now, kind=command['kind'], segment=command['segment']
        )
        if command['kind'] == 'prepare':
            entry['update_id'] = command['update']['id']
        if result is None:
            preparation_rejections.append(dict(entry, reason='too_late_or_inactive'))
        else:
            preparations.append(dict(entry, motion=result))
            if command['kind'] == 'prepare':
                preparing[command['side']] = (command['segment'], command['update']['id'])
            else:
                preparing.pop(command['side'], None)

    peers = {
        side: peer_factory(
            side,
            world.cameras(side),
            timing,
            post,
            command_sink,
            seed=seed,
            case=case,
            preparation_sink=preparation_sink,
        )
        for side in (1, -1)
    }
    capture_total = 0
    capture_completed = 0
    for side, peer in peers.items():
        rng = random.Random(seed + case + (0 if side == 1 else 100003))
        schedules = capture_schedule(seed, case + (0 if side == 1 else 100003), end_s=duration)
        for camera, times in enumerate(schedules):
            for index, capture_s in enumerate(times):
                capture_total += 1
                capture_s = float(capture_s)
                arrival = max(
                    capture_s,
                    capture_s
                    + (timing.delivery_ms + rng.uniform(-timing.jitter_ms, timing.jitter_ms))
                    / 1000,
                )
                capture_id = f'{side}:{camera}:{index}'

                def capture(
                    peer=peer,
                    side=side,
                    camera=camera,
                    at=capture_s,
                    arrival=arrival,
                    capture_id=capture_id,
                ):
                    nonlocal capture_completed
                    world.advance(at)
                    renderer.update_scene(
                        world.data, camera=f'sensor{camera + (0 if side == 1 else 2)}'
                    )
                    if arms is not None:
                        add_parts(renderer.scene, arms.parts(at), world.model)
                    image = renderer.render().copy()
                    if film is not None:
                        film.keep(capture_id, image)
                    peer.capture(
                        dict(
                            id=capture_id,
                            camera=camera,
                            capture_s=at,
                            payload=image,
                        ),
                        arrival,
                    )
                    capture_completed += 1
                    if progress is not None and (
                        capture_completed % 8 == 0 or capture_completed == capture_total
                    ):
                        progress(
                            dict(
                                stage='camera',
                                completed=capture_completed,
                                total=capture_total,
                            )
                        )
                    if progress is not None and capture_completed == capture_total:
                        progress(dict(stage='finishing'))

                post(capture_s, 0.75, capture)
    if progress is not None:
        progress(dict(stage='camera', completed=0, total=capture_total))
    # Only clock events drive execution. Never inspect world events/ball state.
    while events:
        now, _, _, callback = heapq.heappop(events)
        callback()
    world.advance(
        max(world.time, duration, max((c['hit_time_s'] + 0.06 for c in accepted), default=0.0))
    )
    return peers, dict(
        recording_duration_s=duration,
        command_budget=budget,
        accepted_commands=accepted,
        rejected_commands=rejected,
        preparations=preparations,
        preparation_rejections=preparation_rejections,
        stop_reason='recording_duration_limit',
    )
