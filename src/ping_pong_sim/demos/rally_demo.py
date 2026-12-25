"""Continuous camera-only peers in one native world; truth is evaluator-only."""

from time import perf_counter
import mujoco as m
import numpy as np
from ping_pong_sim.physics.world_profile import WORLD_PROFILE
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.demos.camera_views import CameraFilm
from ping_pong_sim.demos.rgb_demo import png, validate
from ping_pong_sim.scenarios.return_targets import TARGET_GALLERY_VERSION
from ping_pong_sim.simulation.rally_world import RallyWorld
from ping_pong_sim.demos.rally_runtime import run_autonomous_world

TARGET_HOLD_S = 0.25
VIEW_WIDTH, VIEW_HEIGHT = 640, 400


def rally_failure(events, side, begin, end):
    """Evaluator-only; never used to choose interception or racket motion."""
    relevant = [e for e in events if begin - 1e-9 <= e['time_s'] <= end + 1e-9]
    hits = [e for e in relevant if e['object'] in ('racket_geom', 'racket_negative_geom')]
    expected = 'racket_geom' if side == 1 else 'racket_negative_geom'
    if any(e['object'] not in ('table', 'racket_geom', 'racket_negative_geom') for e in relevant):
        return 'net_or_environment_contact'
    if len(hits) != 1 or hits[0]['object'] != expected:
        return 'missed_or_multiple_racket_contacts'
    tables = [e for e in relevant if e['object'] == 'table' and e['time_s'] < hits[0]['time_s']]
    if len(tables) != 1 or side * tables[0]['position'][0] <= 0:
        return 'invalid_receive_bounce'
    return None


def make_batch(config, *, progress=None):
    from threadpoolctl import threadpool_limits

    # Match the existing process lanes' single-thread numerical libraries.
    with threadpool_limits(limits=1):
        return _make_batch(config, progress=progress)


def _make_batch(config, *, progress=None):
    seed, case, mode = config['seed'], config['case'], config['mode']
    validate(seed, case, mode)
    if mode != 'clean':
        raise ValueError('Simple rally currently supports clean RGB only')
    turns = int(config.get('rally_turns', 8))
    if not 1 <= turns <= 24:
        raise ValueError('rally_turns must be 1..24')
    started = perf_counter()
    if progress is not None:
        progress(dict(stage='initializing'))
    world = RallyWorld(seed, case)
    film = CameraFilm() if config.get('camera_pictures', False) else None
    with m.Renderer(world.model, height=480, width=640) as renderer:
        peers, execution = run_autonomous_world(
            world, renderer, config, progress=progress, film=film, arms=world.arms
        )
    # All controller work has ended. Truth below affects scoring/rendering only.
    if progress is not None:
        progress(dict(stage='outgoing'))
    playback_end = finish_outgoing_flight(world)
    world.record_final_sample()
    legs = sorted(
        (leg for peer in peers.values() for leg in peer.export()),
        key=lambda leg: (leg['origin_s'], leg['side']),
    )
    returns = return_landings(world.events, legs)
    hits = [e for e in world.events if e['object'] in ('racket_geom', 'racket_negative_geom')]
    legal = 0
    previous = 0.0
    failures = []
    for hit in hits:
        side = 1 if hit['object'] == 'racket_geom' else -1
        failure = rally_failure(world.events, side, previous, hit['time_s'] + 1e-9)
        legal += failure is None
        if failure:
            failures.append(dict(time_s=hit['time_s'], reason=failure))
        previous = hit['time_s'] + 1e-8
    if returns and not returns[-1]['landed_in']:
        failures.append(dict(time_s=returns[-1]['hit_time_s'], reason='outgoing_return_out'))
    from ping_pong_sim.simulation.rally_arm import attach_arms

    if progress is not None:
        progress(dict(stage='arms'))
    arm_kinematics = attach_arms(world.samples, world.arms)
    assets = render_playback(
        world.xml,
        world.samples,
        legs,
        events=world.events,
        progress=progress,
        overlay_variants=config.get('playback_overlay_variants', False),
    )
    if film is not None:
        assets.update(film.pictures)
    continuous = {
        str(side): dict(
            acquisition=peer.acquisition,
            observations=peer.observations,
            incoming_events=peer.detection_events,
            trace=peer.trace,
            cameras=[
                dict(
                    position=camera.observer.position.tolist(),
                    rotation_to_world=camera.observer.rotation_to_world.tolist(),
                )
                for camera in peer.cameras
            ],
        )
        for side, peer in peers.items()
    }
    return dict(
        settings=dict(seed=seed, case=case, mode=mode),
        duration_s=world.time,
        samples=world.samples,
        events=world.events,
        legs=legs,
        playback_end=playback_end,
        arm_kinematics=arm_kinematics,
        continuous_peers=continuous,
        execution=execution,
        return_landings=returns,
        racket_motion=dict(
            type='persistent prescribed C2 pose trajectories',
            commands={str(side): motion.commands for side, motion in world.motion.items()},
            preparations={str(side): motion.preparations for side, motion in world.motion.items()},
            planned_paths={
                str(side): motion.planned_paths() for side, motion in world.motion.items()
            },
            limits="Six-axis arms follow the rackets kinematically and appear in both controllers' camera images; no arm feedback, enforced motor limits, torque dynamics or collision-free planning. Ball-racket collision remains active in every phase.",
        ),
        contact_diagnostics=dict(
            max_penetration_m=world.max_penetration,
            activation_overlap=list(world.activation_overlap.values()),
        ),
        summary=dict(
            legal_receives=legal,
            opponent_table_returns=sum(r['landed_in'] for r in returns),
            attempted_receives=len(legs),
            stop_reason=execution['stop_reason'],
            evaluation_failures=failures,
            offline_generation_wall_s=perf_counter() - started,
        ),
        target_gallery_version=TARGET_GALLERY_VERSION,
        timing_scope='Continuous per-peer perception with three independent modeled lanes each; measured callback costs, not process-isolated throughput. All acquired frames drain. Segments start from own camera-observed incoming motion only.',
        world_scope='One continuous native world. No opponent commands, commanded handoff, contact-driven cycle start/stop, state sharing or outcome-based retries. Ground truth is read only after controller execution for evaluation.',
    ), assets


def finish_outgoing_flight(world, timeout_s=2.0):
    """Record the last outgoing outcome, without any further controller commands.

    A fixed short tail can end before a legal table landing. Outcome truth only
    decides recording duration here, after all controller work has ended.
    """
    hits = [e for e in world.events if e['object'] in ('racket_geom', 'racket_negative_geom')]
    hit = hits[-1] if hits else None
    deadline = world.time + timeout_s
    while hit:
        contact = next(
            (
                e
                for e in world.events
                if e['time_s'] > hit['time_s']
                and e['object'] not in ('racket_geom', 'racket_negative_geom')
            ),
            None,
        )
        if contact:
            world.advance(max(world.time, contact['time_s'] + 0.25))
            return dict(reason='outgoing_contact', contact=contact)
        if world.time >= deadline - 1e-9:
            return dict(reason='outgoing_timeout', contact=None)
        world.advance(min(deadline, world.time + 1 / 60))
    world.advance(world.time + 0.25)
    return dict(reason='no_racket_contact', contact=None)


def return_landings(events, legs):
    """First outgoing environment contact, scored independently from target aims."""
    result = []
    rackets = {'racket_geom': 1, 'racket_negative_geom': -1}
    for i, event in enumerate(events):
        if event['object'] not in rackets:
            continue
        side = rackets[event['object']]
        later = []
        for other in events[i + 1 :]:
            if other['object'] in rackets:
                break
            later.append(other)
        first = later[0] if later else None
        landed = bool(
            first
            and first['object'] == 'table'
            and side * first['position'][0] < 0
            and abs(first['position'][0]) <= WORLD_PROFILE.table_length_m / 2
            and abs(first['position'][1]) <= WORLD_PROFILE.table_width_m / 2
            and first['position'][2] >= WORLD_PROFILE.table_surface_z_m + RADIUS - 0.005
        )
        leg = next(
            (l for l in reversed(legs) if l['side'] == side and l['origin_s'] <= event['time_s']),
            None,
        )
        error = None
        if first and first['object'] == 'table' and leg:
            error = float(
                np.linalg.norm(
                    np.asarray(first['position'][:2]) - [leg['target']['x'], leg['target']['y']]
                )
            )
        result.append(
            dict(
                side=side,
                hit_time_s=event['time_s'],
                landed_in=landed,
                first_environment_contact=first,
                target_error_xy_m=error,
                target_met=landed and error is not None and error <= leg['target']['tolerance_m'],
            )
        )
    return result


def targets_in_flight(events, legs):
    """When each struck ball's target stays on screen: from its hit until just after landing.

    Playback only. The marker outlasts the landing briefly so the miss distance can
    be seen, but never the next hit, when that side may choose another target.
    """
    rackets = {'racket_geom': 1, 'racket_negative_geom': -1}
    intervals = []
    for i, event in enumerate(events):
        side = rackets.get(event['object'])
        if side is None:
            continue
        hit_s = event['time_s']
        leg = next(
            (l for l in reversed(legs) if l['side'] == side and l['origin_s'] <= hit_s), None
        )
        if leg is None:
            continue
        end_s = np.inf
        for later in events[i + 1 :]:
            if later['object'] in rackets:
                end_s = min(end_s, later['time_s'])
                break
            if later['object'] in ('table', 'floor') and end_s == np.inf:
                end_s = later['time_s'] + TARGET_HOLD_S
        intervals.append((hit_s, end_s, leg['target']))
    return intervals


def visible_targets(time_s, legs, in_flight):
    """The newest aim, plus the aim of any ball that has been hit but not yet landed."""
    shown = [leg['target'] for leg in legs if leg['origin_s'] <= time_s][-1:]
    for begin_s, end_s, target in in_flight:
        if begin_s <= time_s < end_s and target not in shown:
            shown.append(target)
    return shown


def playback_camera():
    """The one viewpoint shared by the browser demo and recorded videos."""
    camera = m.MjvCamera()
    camera.lookat[:] = [0, 0, 0.15]
    camera.distance = 4.8
    camera.azimuth = 120
    camera.elevation = -26
    return camera


def render_playback(xml, samples, legs, *, events=(), progress=None, overlay_variants=False):
    """Native render-only replay; recorded poses never feed the controllers."""
    from ping_pong_sim.simulation.rally_arm import arm_parts, with_arm_meshes

    model = m.MjModel.from_xml_string(*with_arm_meshes(xml))
    data = m.MjData(model)
    camera = playback_camera()
    assets = {}
    in_flight = targets_in_flight(events, legs)
    from ping_pong_sim.demos.timing_render import add_target, add_path
    from ping_pong_sim.demos.arm_gallery import add_parts

    if progress is not None:
        progress(dict(stage='rendering', completed=0, total=len(samples)))
    with m.Renderer(model, height=VIEW_HEIGHT, width=VIEW_WIDTH) as renderer:
        for i, sample in enumerate(samples):
            data.qpos[:] = sample['qpos']
            m.mj_forward(model, data)
            renderer.update_scene(data, camera=camera)
            for side, state in sample.get('arms', {}).items():
                parts = arm_parts(int(side), state, sample['rackets'][side])
                add_parts(renderer.scene, parts, model)
            base_geoms = renderer.scene.ngeom
            targets = visible_targets(sample['time_s'], legs, in_flight)
            visibility = ((True, True), (True, False), (False, True), (False, False))
            for show_path, show_target in visibility if overlay_variants else visibility[:1]:
                renderer.scene.ngeom = base_geoms
                if show_path:
                    add_path(
                        renderer.scene,
                        [s['position'] for s in samples[: i + 1]],
                        [1, 0.8, 0.15, 1],
                    )
                for target in targets if show_target else ():
                    add_target(
                        renderer.scene,
                        [target[k] for k in ('x', 'y', 'z')],
                        [1, 0.2, 0.7, 1],
                    )
                key = (2, i, False) if show_path and show_target else (2, i, show_path, show_target)
                assets[key] = png(renderer.render().copy())
            if progress is not None:
                progress(dict(stage='rendering', completed=i + 1, total=len(samples)))
    return assets
