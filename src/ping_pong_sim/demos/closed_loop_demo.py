"""Camera-derived physical return with virtual real-time latency accounting."""

import argparse
from concurrent.futures import Future
from threading import Lock
from dataclasses import asdict
from http.server import ThreadingHTTPServer
from time import perf_counter
import numpy as np
from .timing_demo import Demo as TimingDemo, make_batch
from .rgb_demo import handler
from .rgb_table_scene import flight_info, receive_gallery
from ..timing_return import execute_return, eligible_return_updates, ReturnTarget
from ..virtual_time import TimingConfig, timing_query_values
from .closed_loop_render import render_execution
from .return_targets import query_target, scenario_target, TARGET_GALLERY_VERSION


def commit_metrics(updates, config, estimates=None):
    """Physical-command eligibility is stricter than the hit-time diagnostic."""
    if config.receive_after_bounce:
        from ..bounce_receive import select_receive_commit

        chosen, cutoff, _ = select_receive_commit(updates, estimates or [], config)
        cutoff = config.hit_time_s - 0.04 if cutoff is None else cutoff
        valid = [] if chosen is None else [chosen]
    else:
        cutoff = max(0.31, config.hit_time_s - 0.04)
        valid = eligible_return_updates(updates, cutoff, 'aware')
    return dict(
        commit_cutoff_s=cutoff,
        return_plans_valid_at_commit=len(valid),
        return_plan_available_at_commit=bool(valid),
        return_plans_after_commit=sum(
            u['effective_s'] > cutoff and u['result'].get('return_plan') is not None
            for u in updates
        ),
    )


def _extend_replay_events(events, hit_time_s, end):
    """Extend replay in place while retaining the original scheduling fields."""
    last = events[-1]
    for time_s in np.linspace(hit_time_s, end, 79)[1:]:
        age_ms = last['observation_age_ms']
        if age_ms is not None:
            age_ms += 1000 * (time_s - hit_time_s)
        events.append(
            dict(
                last,
                time_s=float(time_s),
                worker='idle',
                queued=0,
                observation_age_ms=age_ms,
            )
        )


def _annotate_table_hits(events, pipeline):
    """Expose camera-only decisions at solver completion, never at capture time."""
    estimates = pipeline.get('estimates') or pipeline['updates']
    table_hits = [
        dict(
            update_id=update['id'],
            available_s=update['available_s'],
            evidence=update['result']['table_hit'],
        )
        for update in estimates
        if update['result'].get('table_hit') is not None
    ]
    for event in events:
        available = [hit for hit in table_hits if hit['available_s'] <= event['time_s']]
        event['table_hit_detection'] = available[-1] if available else None
    return table_hits


def _annotate_requested_return(events, pipeline, record, policy, config, target):
    """Annotate replay events with the plan available under one timing policy."""
    for event in events:
        if config.receive_after_bounce:
            from ..bounce_receive import select_receive_commit

            active, _, _ = select_receive_commit(
                pipeline['updates'],
                pipeline.get('estimates', []),
                config,
                policy,
                until_s=event['time_s'],
            )
            if policy == 'aware':
                prepared = eligible_return_updates(pipeline['updates'], event['time_s'], policy)
                latest = (
                    max(prepared, key=lambda update: update['effective_s']) if prepared else None
                )
                event['receive_preparation'] = (
                    None
                    if latest is None
                    else dict(
                        update_id=latest['id'],
                        hit_time_s=latest['result']['return_plan']['deadline_s'],
                        receive=latest['result'].get('receive'),
                    )
                )
        else:
            eligible = eligible_return_updates(
                pipeline['updates'],
                min(event['time_s'], record['commit_cutoff_s']),
                policy,
            )
            active = max(eligible, key=lambda update: update['effective_s']) if eligible else None
        if policy == 'aware':
            event['active_update'] = None if active is None else active['id']
            event['solved_path_world'] = (
                [] if active is None else active['result']['curve_world'][::8]
            )
        path = [] if active is None else active['result']['return_plan']['requested_outgoing_path']
        if active is not None and policy == 'ignored':
            path = (
                np.asarray(path)
                + np.asarray(active['ignored_point'])
                - np.asarray(active['aware_point'])
            ).tolist()
        event.setdefault('requested_paths', {})[policy] = path
        event['target_position'] = target.position
        event.setdefault('interception_points', {})[policy] = (
            None if active is None else active[policy + '_point']
        )


def _outgoing_worker_at(time_s, pipeline, observer, previous_worker):
    """Preserve replay precedence: incoming drain, RGB detection, then fitting."""
    worker = previous_worker
    running = [
        job
        for job in pipeline['jobs']
        if any(
            job.get(stage + '_start_s', float('inf')) <= time_s < job.get(stage + '_end_s', 0.0)
            for stage in ('detection', 'estimation', 'solver')
        )
    ]
    if running:
        worker = 'draining incoming ' + running[0]['id']
    if any(
        detection['detection_start_s'] <= time_s < detection['available_s']
        for detection in observer['detections']
    ):
        worker = 'outgoing RGB detection'
    if (
        observer['fit_start_s'] is not None
        and observer['fit_start_s'] <= time_s < observer['fit_available_s']
    ):
        worker = 'outgoing state estimation'
    return worker


def _annotate_outgoing_observations(events, pipeline, executions, observations):
    """Mutate replay visibility using delivery and completed-processing times."""
    for event in events:
        time_s = event['time_s']
        event['outgoing_delivered'] = {}
        event['outgoing_observed'] = {}
        if time_s > executions['aware']['hit_time_s']:
            event['worker'] = _outgoing_worker_at(
                time_s,
                pipeline,
                observations['aware'],
                event.get('worker'),
            )
        event['contact'] = {}
        event['observer_fit'] = {}
        for policy in ('aware', 'ignored'):
            observer = observations[policy]
            record = executions[policy]
            event['contact'][policy] = (
                record['contact_time'] is not None and record['contact_time'] <= time_s
            )
            delivered = []
            observed = []
            for camera in range(2):
                arrived = [
                    capture
                    for capture in observer['captures']
                    if capture['camera'] == camera and capture['arrival_s'] <= time_s
                ]
                delivered.append(
                    max(arrived, key=lambda capture: capture['capture_s']) if arrived else None
                )
                completed = [
                    detection
                    for detection in observer['detections']
                    if detection['camera'] == camera and detection['available_s'] <= time_s
                ]
                observed.append(completed[-1] if completed else None)
            event['outgoing_delivered'][policy] = delivered
            event['outgoing_observed'][policy] = observed
            event['observer_fit'][policy] = (
                observer['fit']
                if observer['fit_available_s'] is not None and observer['fit_available_s'] <= time_s
                else None
            )


def _summarize_execution(record, observer, updates, target, *, receive_after_bounce):
    """Read execution results without conflating predicted and physical errors."""
    chosen = next(
        (update for update in updates if update['id'] == record['committed_update']), None
    )
    plan = None if chosen is None else chosen['result']['return_plan']
    requested = None if chosen is None else plan['requested_outgoing_velocity']
    actual = record['outgoing']
    target_time = record['hit_time_s'] + target.duration_s
    at_target = [
        float(np.interp(target_time, record['times'], np.asarray(record['positions'])[:, axis]))
        for axis in range(3)
    ]
    actual_error = float(np.linalg.norm(np.asarray(at_target) - target.position))
    velocity_error = None
    if actual is not None and requested is not None:
        velocity_error = float(np.linalg.norm(np.asarray(actual['velocity']) - requested))
    return dict(
        contact_count=record['contact_count'],
        contact_time_s=record['contact_time'],
        hit_time_s=record['hit_time_s'],
        receive_after_bounce=receive_after_bounce,
        receive_commit_reason=record['receive_commit_reason'],
        legal_receive=record['legal_receive'],
        receive=None if chosen is None else chosen['result'].get('receive'),
        incoming_table_contacts=record['incoming_table_contacts'],
        activation_overlap_m=record.get('activation_overlap_m'),
        max_racket_penetration_m=record.get('max_racket_penetration_m'),
        committed_update=record['committed_update'],
        commit_cutoff_s=record['commit_cutoff_s'],
        target=asdict(target),
        target_position=target.position,
        target_time_s=target_time,
        solver_status=None if plan is None else plan['solver_status'],
        contact_model=None if plan is None else plan['contact_model'],
        incoming_timestep_s=record['incoming_timestep_s'],
        contact_timestep_s=record['contact_timestep_s'],
        predicted_target_error_m=None if plan is None else plan['predicted_target_error_m'],
        actual_position_at_target_time=at_target,
        actual_target_error_m=actual_error,
        physical_target_met=actual is not None and actual_error <= target.tolerance_m,
        requested_outgoing_velocity=requested,
        actual_outgoing_diagnostic=actual,
        outgoing_velocity_error_m_s=velocity_error,
        environment_contacts=record['environment_contacts'],
        observed_detection_counts=[
            sum(
                detection['row'] is not None and detection['camera'] == camera
                for detection in observer['detections']
            )
            for camera in range(2)
        ],
        camera_derived_outgoing_fit=observer['fit'],
        outgoing_fit_available_s=observer['fit_available_s'],
    )


def finish_physical(
    seed,
    case,
    mode,
    config,
    pipeline,
    events,
    captures,
    detections,
    errors,
    assets,
    cameras,
    started,
    target=None,
):
    target = target or ReturnTarget()
    end = config.hit_time_s + 0.65
    _extend_replay_events(events, config.hit_time_s, end)
    table_hits = _annotate_table_hits(events, pipeline)
    executions = {}
    observations = {}
    worker_free = max(
        (
            max(j.get(s + '_end_s', 0.0) for s in ('detection', 'estimation', 'solver'))
            for j in pipeline['jobs']
        ),
        default=0.0,
    )
    for side, policy in ((2, 'aware'), (3, 'ignored')):
        record = execute_return(
            seed,
            case,
            pipeline['updates'],
            config,
            policy=policy,
            estimates=pipeline.get('estimates'),
        )
        _annotate_requested_return(events, pipeline, record, policy, config, target)
        views, observer = render_execution(
            record,
            events,
            cameras,
            config,
            side=side,
            worker_free_s=worker_free,
            seed=seed,
            mode=mode,
        )
        assets.update(views)
        executions[policy] = record
        observations[policy] = observer
    _annotate_outgoing_observations(events, pipeline, executions, observations)
    pipeline['metrics'].update(
        commit_metrics(pipeline['updates'], config, pipeline.get('estimates'))
    )
    summary = {
        policy: _summarize_execution(
            record,
            observations[policy],
            pipeline['updates'],
            target,
            receive_after_bounce=config.receive_after_bounce,
        )
        for policy, record in executions.items()
    }
    summary.update(
        scheduler=pipeline['metrics'],
        solve_errors=errors,
        offline_generation_wall_s=perf_counter() - started,
        execution='Physical MuJoCo moving-racket contact, no ball-state substitution; outgoing RGB observation. Specified position/time target via accepted direct-contact solver; predictor and physical target errors are separate.',
    )
    jobs = [
        {k: v for k, v in j.items() if k not in ('payload', 'solver_result', 'estimation_result')}
        for j in pipeline['jobs']
    ]
    return dict(
        settings=dict(seed=seed, case=case, mode=mode),
        target=asdict(target),
        timing=asdict(config),
        duration_s=end,
        flight=flight_info(seed, case, receive=receive_gallery(config)),
        captures=captures,
        events=events,
        deliveries=pipeline['deliveries'],
        jobs=jobs,
        updates=pipeline['updates'],
        trace=pipeline['trace'],
        queue_history=pipeline.get('queue_history', []),
        detections=detections,
        summary=summary,
        observations=observations,
        executions=executions,
        estimates=pipeline.get('estimates', []),
        scheduler_execution=pipeline.get('execution', dict(backend='serial_virtual')),
        table_hit_detection=dict(
            history=table_hits,
            scope=(
                'Receive mode: prepare and commit from predicted rebound; newer contradictory estimates invalidate plans. Camera confirmation refines but is not required. Physical legality is scored independently.'
                if config.receive_after_bounce
                else 'Camera-only segmentation; fixed-hit diagnostic does not enforce legal-rally timing.'
            ),
        ),
        note='Incoming detector+fit+inverse planning wall time charged 1:1. Receive mode uses adaptive hit time, sparse camera corrections and prediction-based commitment; fixed mode commits at max(310ms,deadline-40ms). Unlimited racket stroke; no truth feedback. Outgoing observer is passive FIFO after incoming drains.',
    ), assets


class Demo(TimingDemo):
    def __init__(self):
        super().__init__()
        self._generation_lock = Lock()
        self._pending = {}

    def generate(self, seed, case, mode, config, target=None):
        target = target or scenario_target(seed, case, config.receiving_side)
        # Coalesce only overlapping identical requests (e.g. browser reload).
        # A later explicit Generate still performs a fresh measured run.
        key = (seed, case, mode, config, target)
        with self.lock:
            pending = self._pending.get(key)
            owner = pending is None
            if owner:
                pending = Future()
                self._pending[key] = pending
        if not owner:
            return pending.result()
        try:
            # Keep native rendering serialized, but do not hold the asset lock
            # during expensive computation or make duplicate requests queue runs.
            with self._generation_lock:
                batch, assets = make_batch(seed, case, mode, config, physical=True, target=target)
                with self.lock:
                    self.revision += 1
                    batch['revision'] = self.revision
                    self.batch, self.assets = batch, assets
            pending.set_result(batch)
            return batch
        except BaseException as exc:
            pending.set_exception(exc)
            raise
        finally:
            with self.lock:
                self._pending.pop(key, None)


def generate_query(demo, query):
    values = timing_query_values(query, physical=True)
    seed = int(query.get('seed', ['20261207'])[0])
    case = int(query.get('case', ['0'])[0])
    config = TimingConfig(**values)
    target_mode, target = query_target(query, seed, case, config)
    batch = demo.generate(seed, case, query.get('mode', ['clean'])[0], config, target)
    if isinstance(batch, dict):
        batch['target_mode'] = target_mode
        batch['target_gallery_version'] = (
            TARGET_GALLERY_VERSION if target_mode == 'varied' else None
        )
    return batch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = ThreadingHTTPServer(
        (args.host, args.port), handler(Demo(), 'closed_loop_demo.html', generate_query)
    )
    print(f'Closed-loop camera return http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
