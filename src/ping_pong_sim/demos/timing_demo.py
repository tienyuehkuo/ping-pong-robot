"""Virtual-real-time RGB point-interception demo, without racket dynamics."""

import argparse
from dataclasses import asdict
from http.server import ThreadingHTTPServer
from threading import RLock
from time import perf_counter
import numpy as np
from ping_pong_sim.perception.image_effects import degrade
from ping_pong_sim.demos.rgb_demo import png, handler, validate
from ping_pong_sim.scenarios.serves import flight_info, receive_gallery
from ping_pong_sim.simulation.table_scene import render_case
from ping_pong_sim.control.timing_config import TimingConfig, timing_query_values
from ping_pong_sim.control.virtual_time import run_pipeline
from ping_pong_sim.demos.timing_render import render


def sample_curve(result, t):
    times = result['curve_times_s']
    points = result['curve_world']
    if t < times[0] - 1e-9 or t > times[-1] + 1e-9:
        return None
    return [float(np.interp(t, times, np.asarray(points)[:, i])) for i in range(3)]


def plan_points(update, deadline):
    """Both plans use exactly the same causally obtained fitted curve.

    The ignored baseline wrongly resets the newest observation time to the
    command's effective time. All curve computation was charged to its solve.
    Activation dispatch/interpolation is modeled instantaneous in both policies.
    """
    result = update['result']
    aware = sample_curve(result, deadline)
    wrong_time = deadline - (update['effective_s'] - update['latest_capture_s'])
    ignored = sample_curve(result, wrong_time)
    return aware, ignored


def make_batch(seed=20261207, case=0, mode='clean', config=None, *, physical=False, target=None):
    config = config or (
        TimingConfig(receive_after_bounce=True, hit_time_s=1.2) if physical else TimingConfig()
    )
    if config.rail_loops and not physical:
        raise ValueError('rail_loops requires physical=True')
    if config.receive_after_bounce and not physical:
        raise ValueError('receive_after_bounce requires the physical return demo')
    validate(seed, case, mode)
    started = perf_counter()
    if config.receive_after_bounce:
        from ping_pong_sim.control.bounce_receive import CAPTURE_END_S

        times, cameras, images, _, _ = render_case(
            seed,
            case,
            capture_end_s=CAPTURE_END_S,
            allow_contacts=True,
            receive=receive_gallery(config),
        )
    else:
        times, cameras, images, _, _ = render_case(seed, case)
    assets, captures, metadata = {}, [], []
    rngs = [np.random.default_rng([seed, case, i + 500]) for i in range(2)]
    for camera, ts in enumerate(times):
        for frame, t in enumerate(ts):
            image = degrade(images[camera][frame], mode, rngs[camera])
            cid = f'{camera}:{frame}'
            captures.append(dict(id=cid, camera=camera, capture_s=float(t), payload=image))
            metadata.append(dict(id=cid, camera=camera, frame=frame, capture_s=float(t)))
            assets[(camera, frame, False)] = png(image)
    from ping_pong_sim.control.controller_callbacks import controller_callbacks
    from ping_pong_sim.control.process_lanes import ProcessCallback

    callbacks = controller_callbacks(cameras, config, physical, target)
    detect, solve, plan = (callbacks[name] for name in ('detect', 'solve', 'plan'))
    refresh = callbacks['refresh']
    process_callbacks = None
    if (
        physical
        and config.scheduler == 'concurrent'
        and not (config.anytime or config.rail_loops or config.estimator_refresh)
    ):
        args = (cameras, config, physical, target)
        process_callbacks = {
            stage: ProcessCallback(controller_callbacks, args, name)
            for stage, name in (
                ('detection', 'detect'),
                ('estimation' if physical else 'solver', 'solve'),
            )
        }
        if physical:
            process_callbacks['solver'] = ProcessCallback(controller_callbacks, args, 'plan')

    pipeline = run_pipeline(
        captures,
        config,
        detect,
        solve,
        seed=seed + case,
        realtime=True,
        plan=plan if physical else None,
        refresh=refresh,
        process_callbacks=process_callbacks,
    )
    if config.receive_after_bounce:
        acquired = {d['id'] for d in pipeline['deliveries']}
        omitted = [c for c in metadata if c['id'] not in acquired]
        metadata = [c for c in metadata if c['id'] in acquired]
        for c in omitted:
            assets.pop((c['camera'], c['frame'], False), None)
    observation_audit = [
        dict(id=j['id'], **j['detection'])
        for j in pipeline['jobs']
        if j.get('detection') is not None
    ]
    solve_errors = [
        value['error']
        for j in pipeline['jobs']
        for value in (j.get('estimation_result'), j.get('solver_result'))
        if isinstance(value, dict) and value.get('error')
    ]
    # Fit objects are private controller state, never JSON export payloads.
    for item in pipeline.get('estimates', []):
        item['result'].pop('_fit', None)
    for update in pipeline['updates']:
        update['result'].pop('_fit', None)
    for job in pipeline['jobs']:
        value = job.get('estimation_result', job.get('solver_result'))
        if value is not None:
            value.pop('_fit', None)
            job['processing_stages'] = value.get('processing_stages', [])
        elif job.get('refresh', {}).get('interrupted'):
            job['processing_stages'] = [
                dict(
                    stage='incoming_estimation',
                    start_offset_s=0.0,
                    end_offset_s=job['estimation_end_s'] - job['estimation_start_s'],
                )
            ]
    for update in pipeline['updates']:
        failed = not update['result']['curve_times_s']
        update['usable'] = update['activated'] and not failed
        deadline = (
            (update['result'].get('return_plan') or {}).get('deadline_s', config.hit_time_s)
            if config.receive_after_bounce
            else config.hit_time_s
        )
        update['aware_point'], update['ignored_point'] = (
            plan_points(update, deadline) if not failed else (None, None)
        )
        # Optional audit-only path: no truth state is available to either callback.
    active_updates = [
        u for u in pipeline['updates'] if u['usable'] and u['aware_point'] is not None
    ]
    active_updates.sort(key=lambda u: u['effective_s'])
    deliveries = pipeline['deliveries']
    events = []
    for t in np.linspace(0.0, config.hit_time_s, 61):
        eligible = [u for u in active_updates if u['effective_s'] <= t + 1e-12]
        active = eligible[-1] if eligible else None
        delivered = []
        for camera in range(2):
            arrived = [
                d for d in deliveries if d['camera'] == camera and d['arrival_s'] <= t + 1e-12
            ]
            delivered.append(max(arrived, key=lambda d: d['capture_s']) if arrived else None)
        running = [
            stage + ' ' + str(j['id'])
            for j in pipeline['jobs']
            for stage in ('detection', 'estimation', 'solver')
            if j.get(stage + '_start_s', float('inf')) <= t < j.get(stage + '_end_s', 0.0)
        ]
        worker = ' + '.join(running) or 'idle'
        # Replay queue depth includes only jobs actually pending at this instant.
        delivered_ids = {d['id'] for d in deliveries if d['arrival_s'] <= t}
        processed_ids = {
            j['id'] for j in pipeline['jobs'] if j.get('detection_start_s', float('inf')) <= t
        }
        # Exact queue/drop state is reconstructed below from timestamped scheduler trace.
        dropped_ids = {
            j['id']
            for j in pipeline['jobs']
            if j.get('status')
            in ('superseded_pending', 'stale_delivery', 'stale_pending', 'stale_dropped')
            and j.get('drop_s', float('inf')) <= t
        }
        queued = max(0, len(delivered_ids - processed_ids - dropped_ids))
        if 'queue_history' in pipeline:
            states = [q for q in pipeline['queue_history'] if q['time_s'] <= t]
            queued = states[-1]['depth'] if states else 0
        event = dict(
            time_s=float(t),
            worker=worker,
            queued=queued,
            delivered=delivered,
            active_update=None if active is None else active['id'],
            observation_age_ms=None if active is None else 1000 * (t - active['latest_capture_s']),
            aware_point=None if active is None else active['aware_point'],
            ignored_point=None if active is None else active['ignored_point'],
            solved_path_world=[] if active is None else active['result']['curve_world'][::8],
        )
        events.append(event)
    if physical:
        from ping_pong_sim.demos.return_batch import finish_physical

        return finish_physical(
            seed,
            case,
            mode,
            config,
            pipeline,
            events,
            metadata,
            observation_audit,
            solve_errors,
            assets,
            cameras,
            started,
            target,
        )
    views, truth = render(seed, case, events, config.hit_time_s)
    assets.update(views)
    final = events[-1]

    def error(point):
        if point is None or mode in ('blank', 'distractor_only'):
            return None
        return float(np.linalg.norm(np.asarray(point) - truth))

    pipeline['metrics']['usable_updates_by_deadline'] = len(active_updates)
    summary = dict(
        deadline_s=config.hit_time_s,
        plan_available=final['aware_point'] is not None,
        compensated_contact_error_m=error(final['aware_point']),
        ignored_contact_error_m=error(final['ignored_point']),
        active_update=final['active_update'],
        observation_age_ms=final['observation_age_ms'],
        scheduler=pipeline['metrics'],
        solve_errors=solve_errors,
        offline_generation_wall_s=perf_counter() - started,
        diagnostic_truth_contact_point=truth,
        policy='same fitted states and activation times; only timestamp compensation differs',
        execution='Ideal contact point at fixed deadline; no physical racket/contact or return flight',
    )
    # Remove image payloads; preserve all scheduled jobs, including post-deadline work.
    jobs = [
        {k: v for k, v in j.items() if k not in ('payload', 'solver_result')}
        for j in pipeline['jobs']
    ]
    return dict(
        settings=dict(seed=seed, case=case, mode=mode),
        timing=asdict(config),
        flight=flight_info(seed, case),
        captures=metadata,
        events=events,
        deliveries=deliveries,
        jobs=jobs,
        updates=pipeline['updates'],
        trace=pipeline['trace'],
        queue_history=pipeline.get('queue_history', []),
        detections=observation_audit,
        summary=summary,
        scheduler_execution=pipeline.get('execution', dict(backend='serial_virtual')),
        note='Virtual clock excludes physics/rendering overhead. Measured detector+fit+curve planning wall time charged 1:1 plus configured extras; separate perception and estimation/planning lanes. Zero-cost command interpolation. Fixed reaction delay, no actuator limits. Native truth is diagnostic/scoring only; no claim of hard-real-time hardware or actual return-hit execution.',
    ), assets


class Demo:
    def __init__(self):
        self.lock = RLock()
        self.revision = 0
        self.batch = None
        self.assets = {}

    def generate(self, seed, case, mode, config):
        with self.lock:
            batch, assets = make_batch(seed, case, mode, config)
            self.revision += 1
            batch['revision'] = self.revision
            self.batch, self.assets = batch, assets
            return batch


def generate_query(demo, query):
    config = TimingConfig(**timing_query_values(query))
    return demo.generate(
        int(query.get('seed', ['20261207'])[0]),
        int(query.get('case', ['0'])[0]),
        query.get('mode', ['clean'])[0],
        config,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = ThreadingHTTPServer(
        (args.host, args.port), handler(Demo(), 'timing_demo.html', generate_query)
    )
    print(f'Virtual-time demo http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
