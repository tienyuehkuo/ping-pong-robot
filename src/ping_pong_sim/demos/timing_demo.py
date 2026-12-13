"""Virtual-real-time RGB point-interception demo, without racket dynamics."""
import argparse
from dataclasses import asdict
from http.server import ThreadingHTTPServer
from threading import RLock
from time import perf_counter, thread_time
import numpy as np
from ..camera_bearing import frame_to_bearing
from ..multiview_bearing import estimate, EstimationInterrupted
from ..experiments.rgb_bearing_audit import degrade
from .rgb_demo import png, handler, validate
from .rgb_table_scene import render_case, flight_info
from ..virtual_time import TimingConfig, run_pipeline, timing_query_values
from .timing_render import render


def sample_curve(result, t):
    times = result['curve_times_s']; points = result['curve_world']
    if t < times[0]-1e-9 or t > times[-1]+1e-9:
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
    wrong_time = deadline-(update['effective_s']-update['latest_capture_s'])
    ignored = sample_curve(result, wrong_time)
    return aware, ignored


def make_batch(seed=20261207, case=0, mode='clean', config=None, *, physical=False, target=None):
    config = config or TimingConfig()
    if (config.rail_loops or config.gradient_rails) and not physical:
        raise ValueError('rail_loops requires physical=True')
    validate(seed, case, mode)
    started = perf_counter()
    times, cameras, images, _, _ = render_case(seed, case)
    assets, captures, metadata = {}, [], []
    rngs = [np.random.default_rng([seed, case, i+500]) for i in range(2)]
    for camera, ts in enumerate(times):
        for frame, t in enumerate(ts):
            image = degrade(images[camera][frame], mode, rngs[camera])
            cid = f'{camera}:{frame}'
            captures.append(dict(id=cid, camera=camera, capture_s=float(t), payload=image))
            metadata.append(dict(id=cid, camera=camera, frame=frame, capture_s=float(t)))
            assets[(camera, frame, False)] = png(image)
    observation_audit, solve_errors = [], []
    table_hit_detector = None
    refresh = None
    if physical:
        from ..table_hit_detection import TableHitDetector
        from ..estimation_refresh import EstimationRefresh
        if config.estimator_refresh and config.scheduler == 'concurrent':
            refresh = EstimationRefresh()
        if config.gradient_rails:
            from ..gradient_flight import GradientTableHitDetector
            table_hit_detector=GradientTableHitDetector()
        else:
            table_hit_detector = TableHitDetector(
                refresh_check=None if refresh is None else refresh.should_interrupt, rail_loops=config.rail_loops)

    def detect(capture):
        camera = capture['camera']
        wall, cpu = perf_counter(), thread_time()
        obs = frame_to_bearing(capture['payload'], 1+capture['capture_s']-cameras[camera].observer.clock_offset_s, cameras[camera])
        duration, cpu_s = perf_counter()-wall, thread_time()-cpu
        value = dict(camera=camera, capture_s=capture['capture_s'], row=obs.row,
                     detection=asdict(obs.detection), measured_wall_s=duration, measured_cpu_s=cpu_s)
        observation_audit.append(dict(id=capture['id'], **value))
        return value, duration

    def flight_result(fit, table_hit, streams):
        # A precomputed policy curve allows causal dispatch after variable runtime.
        curve_end = 1+config.hit_time_s
        if table_hit is not None and table_hit.get('segment')!='post' and table_hit.get('window_s'):
            curve_end = min(curve_end,table_hit['window_s'][0])
        export_start=perf_counter()
        grid = np.linspace(fit.epoch, max(fit.epoch,curve_end), 33 if config.gradient_rails else 451)
        points = fit.predict(grid)
        if not np.isfinite(points).all():
            raise ValueError('nonfinite fitted curve')
        result = dict(status=fit.status, retained=[len(s) for s in streams],
                      estimator=dict(angular_rms_rad=fit.angular_rms_rad,
                                     evaluations=fit.evaluations),
                      curve_times_s=(grid-1).tolist(), curve_world=points.tolist(),table_hit=table_hit,
                      blocks_previous_plan=curve_end < 1+config.hit_time_s)
        if physical:
            result['_fit'] = fit
            result['return_plan'] = None
        result['provisional'] = bool(fit.evaluations.get('provisional'))
        if config.gradient_rails:
            result['gradient_step']=dict(fit.evaluations,export_wall_s=perf_counter()-export_start)
            result['rail_publish']=bool(fit.evaluations.get('publish',True))
        return result

    def solve(snapshot, emit=None):
        streams = []
        for camera in range(2):
            rows = [o['observation']['row'] for o in snapshot
                    if int(o['camera']) == camera and o['observation']['row'] is not None]
            streams.append(np.array(rows, dtype=float).reshape(-1, 3))
        if min(map(len, streams)) < 2:
            return None
        wall, cpu = perf_counter(), thread_time()
        stages = []
        try:
            table_hit = None
            if table_hit_detector is not None:
                table_hit_detector.iteration_callback = (None if emit is None else
                    lambda candidate, audit: emit(flight_result(candidate, audit, streams)))
            if table_hit_detector is None:
                fit = estimate(streams, [c.observer for c in cameras], angular_sigma_rad=.0015, spin_sigma_rad_s=100.)
            else:
                fit, table_hit = table_hit_detector.update(streams, [c.observer for c in cameras])
            if fit is None:
                duration = perf_counter()-wall
                return dict(status='table_hit_waiting',retained=[len(s) for s in streams],
                            curve_times_s=[],curve_world=[],return_plan=None,table_hit=table_hit,
                            blocks_previous_plan=True,
                            gradient_step=dict(getattr(table_hit_detector,'last_step',{})),
                            rail_wait_for_input=config.gradient_rails and not bool(getattr(table_hit_detector,'last_step',{})),
                            measured_wall_s=duration,measured_cpu_s=thread_time()-cpu,
                            processing_stages=[dict(stage='incoming_estimation',start_offset_s=0.,end_offset_s=duration)]),duration
            result = flight_result(fit, table_hit, streams)
            estimate_end = perf_counter()-wall
            stages.append(dict(stage='incoming_estimation',start_offset_s=0.,end_offset_s=estimate_end))
            if physical:
                result['_fit'] = fit
                result['return_plan'] = None
        except FlightStepPending as exc:
            # A usable numerical iterate is not a completed detector owner.
            # Re-enter the detector on the next immutable scheduler snapshot.
            if exc.candidate is not None:
                result = flight_result(exc.candidate, exc.audit, streams)
            else:
                result = dict(status='flight_step_pending', retained=[len(s) for s in streams],
                    curve_times_s=[], curve_world=[], return_plan=None,
                    table_hit=exc.audit,
                    blocks_previous_plan=bool((exc.audit or {}).get('blocks_previous_plan')),
                    rail_publish=bool((exc.audit or {}).get('blocks_previous_plan')))
            result.update(rail_continue=True, optimizer_converged=False)
        except EstimationInterrupted as exc:
            refresh.interrupted(exc)
            return None, perf_counter()-wall
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            solve_errors.append(str(exc))
            # A failed solve still consumes its measured runtime, but cannot command.
            result = dict(status='fit_failed', retained=[len(s) for s in streams],
                          curve_times_s=[], curve_world=[], error=str(exc))
        duration = perf_counter()-wall
        if not stages:
            stages.append(dict(stage='incoming_estimation',start_offset_s=0.,end_offset_s=duration))
        if physical and result['status']=='fit_failed':
            result.update(blocks_previous_plan=True, return_plan=None)
        stages[-1]['end_offset_s'] = duration
        if config.gradient_rails:
            result.setdefault('gradient_step',dict(getattr(table_hit_detector,'last_step',{})))
            meta=result['gradient_step']
            meta['segmentation_and_handling_wall_s']=max(0.,duration-sum(meta.get(k,0.) for k in ('gradient_wall_s','validation_wall_s','export_wall_s')))
        result.update(measured_wall_s=duration, measured_cpu_s=thread_time()-cpu, processing_stages=stages)
        return result, duration

    incumbent = None
    incumbent_segment = None
    from ..table_hit_detection import FlightStepPending
    from ..timing_return import ReturnStepSession
    return_steps = ReturnStepSession()
    if config.gradient_rails:
        from ..gradient_return import GradientReturnSession
        gradient_return=GradientReturnSession()

    def plan(result, emit=None):
        nonlocal incumbent, incumbent_segment
        from ..timing_return import plan_return
        fit = result.get('_fit') if (config.rail_loops or config.gradient_rails) else result.pop('_fit', None)
        segment = ((result.get('table_hit') or {}).get('segment'),
                   None if (fit is None or config.gradient_rails) else fit.epoch, result.get('plan_epoch'))
        if result.get('blocks_previous_plan') or segment != incumbent_segment:
            incumbent = None
        incumbent_segment = segment
        wall, cpu = perf_counter(), thread_time()
        try:
            def candidate(plan):
                nonlocal incumbent
                incumbent = plan
                if emit is not None:
                    from copy import deepcopy
                    update = deepcopy(result)
                    update.update(return_plan=deepcopy(plan), provisional=True)
                    emit(update)
            if config.gradient_rails:
                if fit is not None and not result.get('blocks_previous_plan'):
                    result['return_plan'],result['gradient_step']=gradient_return.step(
                        fit,config.hit_time_s,target,segment=segment,source=result['rail_source_revision'])
                    result['rail_publish']=bool(result['gradient_step']['publish'])
                else:
                    result.update(return_plan=None,rail_publish=False,rail_wait_for_input=True,gradient_step={})
            elif config.rail_loops:
                if fit is not None and not result.get('blocks_previous_plan'):
                    result['return_plan'], result['rail_continue'] = return_steps.step(
                        fit, config.hit_time_s, target, segment=segment,
                        source=result['rail_source_revision'])
                    result['provisional'] = True
                else:
                    return_steps.incumbent = None
                    result.update(return_plan=None, rail_continue=False)
            else:
                options = {} if emit is None else dict(on_feasible_candidate=candidate, warm_start=incumbent)
                result['return_plan'] = (plan_return(fit, config.hit_time_s, target, **options)
                    if fit is not None and not result.get('blocks_previous_plan') else None)
            if emit is not None and result['return_plan'] is not None:
                incumbent = result['return_plan']
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            solve_errors.append(str(exc))
            result.update(status='plan_failed', return_plan=None, error=str(exc))
        duration = perf_counter()-wall
        result.update(measured_wall_s=duration, measured_cpu_s=thread_time()-cpu,
            processing_stages=[dict(stage='return_hit',start_offset_s=0.,end_offset_s=duration)])
        return result, duration

    pipeline = run_pipeline(captures, config, detect, solve, seed=seed+case, realtime=True,
                            plan=plan if physical else None, refresh=refresh)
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
            job['processing_stages'] = [dict(stage='incoming_estimation',
                start_offset_s=0., end_offset_s=job['estimation_end_s']-job['estimation_start_s'])]
    for update in pipeline['updates']:
        failed = not update['result']['curve_times_s']
        update['usable'] = update['activated'] and not failed
        update['aware_point'], update['ignored_point'] = (plan_points(update, config.hit_time_s)
            if not failed else (None, None))
        # Optional audit-only path: no truth state is available to either callback.
    active_updates = [u for u in pipeline['updates'] if u['usable'] and u['aware_point'] is not None]
    active_updates.sort(key=lambda u: u['effective_s'])
    deliveries = pipeline['deliveries']
    events = []
    for t in np.linspace(0., config.hit_time_s, 61):
        eligible = [u for u in active_updates if u['effective_s'] <= t+1e-12]
        active = eligible[-1] if eligible else None
        delivered = []
        for camera in range(2):
            arrived = [d for d in deliveries if d['camera'] == camera and d['arrival_s'] <= t+1e-12]
            delivered.append(max(arrived, key=lambda d: d['capture_s']) if arrived else None)
        running = [stage+' '+str(j['id']) for j in pipeline['jobs']
                   for stage in ('detection','estimation','solver')
                   if j.get(stage+'_start_s',float('inf')) <= t < j.get(stage+'_end_s',0.)]
        worker = ' + '.join(running) or 'idle'
        # Replay queue depth includes only jobs actually pending at this instant.
        delivered_ids = {d['id'] for d in deliveries if d['arrival_s'] <= t}
        processed_ids = {j['id'] for j in pipeline['jobs'] if j.get('detection_start_s', float('inf')) <= t}
        # Exact queue/drop state is reconstructed below from timestamped scheduler trace.
        dropped_ids = {j['id'] for j in pipeline['jobs'] if j.get('status') in ('superseded_pending', 'stale_delivery', 'stale_pending', 'stale_dropped') and j.get('drop_s', float('inf')) <= t}
        queued = max(0, len(delivered_ids-processed_ids-dropped_ids))
        if 'queue_history' in pipeline:
            states = [q for q in pipeline['queue_history'] if q['time_s'] <= t]
            queued = states[-1]['depth'] if states else 0
        event = dict(time_s=float(t), worker=worker, queued=queued, delivered=delivered,
                     active_update=None if active is None else active['id'],
                     observation_age_ms=None if active is None else 1000*(t-active['latest_capture_s']),
                     aware_point=None if active is None else active['aware_point'],
                     ignored_point=None if active is None else active['ignored_point'],
                     solved_path_world=[] if active is None else active['result']['curve_world'][::8])
        events.append(event)
    if physical:
        from .closed_loop_demo import finish_physical
        return finish_physical(seed, case, mode, config, pipeline, events, metadata,
                               observation_audit, solve_errors, assets, cameras, started, target)
    views, truth = render(seed, case, events, config.hit_time_s)
    assets.update(views)
    final = events[-1]
    def error(point):
        if point is None or mode in ('blank', 'distractor_only'):
            return None
        return float(np.linalg.norm(np.asarray(point)-truth))
    pipeline['metrics']['usable_updates_by_deadline'] = len(active_updates)
    summary = dict(deadline_s=config.hit_time_s, plan_available=final['aware_point'] is not None,
                   compensated_contact_error_m=error(final['aware_point']),
                   ignored_contact_error_m=error(final['ignored_point']),
                   active_update=final['active_update'], observation_age_ms=final['observation_age_ms'],
                   scheduler=pipeline['metrics'], solve_errors=solve_errors,
                   offline_generation_wall_s=perf_counter()-started,
                   diagnostic_truth_contact_point=truth,
                   policy='same fitted states and activation times; only timestamp compensation differs',
                   execution='Ideal contact point at fixed deadline; no physical racket/contact or return flight')
    # Remove image payloads; preserve all scheduled jobs, including post-deadline work.
    jobs = [{k: v for k, v in j.items() if k not in ('payload', 'solver_result')} for j in pipeline['jobs']]
    return dict(settings=dict(seed=seed, case=case, mode=mode), timing=asdict(config),
                flight=flight_info(seed, case), captures=metadata, events=events,
                deliveries=deliveries, jobs=jobs, updates=pipeline['updates'], trace=pipeline['trace'],queue_history=pipeline.get('queue_history',[]),
                detections=observation_audit, summary=summary, scheduler_execution=pipeline.get('execution',dict(backend='serial_virtual')),
                note='Virtual clock excludes physics/rendering overhead. Measured detector+fit+curve planning wall time charged 1:1 plus configured extras; separate perception and estimation/planning lanes. Zero-cost command interpolation. Fixed reaction delay, no actuator limits. Native truth is diagnostic/scoring only; no claim of hard-real-time hardware or actual return-hit execution.'), assets


class Demo:
    def __init__(self):
        self.lock = RLock(); self.revision = 0; self.batch = None; self.assets = {}

    def generate(self, seed, case, mode, config):
        with self.lock:
            batch, assets = make_batch(seed, case, mode, config)
            self.revision += 1; batch['revision'] = self.revision
            self.batch, self.assets = batch, assets
            return batch


def generate_query(demo, query):
    config = TimingConfig(**timing_query_values(query))
    return demo.generate(int(query.get('seed', ['20261207'])[0]),
                         int(query.get('case', ['0'])[0]), query.get('mode', ['clean'])[0], config)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1'); parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), handler(Demo(), 'timing_demo.html', generate_query))
    print(f'Virtual-time demo http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
