"""Controller-only callback factory; one independent persistent owner per lane.

No images are rendered and no world state is provided here. Nested callbacks
are constructed inside workers, never serialized between processes.
"""

from dataclasses import asdict
from functools import partial
from time import perf_counter, thread_time
import numpy as np
from ping_pong_sim.perception.camera_bearing import frame_to_bearing
from ping_pong_sim.estimation.multiview_bearing import estimate, EstimationInterrupted


def _observation_streams(snapshot, camera_count=2):
    """Build per-camera measurement arrays without mutating scheduler history."""
    streams = []
    for camera in range(camera_count):
        rows = [
            item['observation']['row']
            for item in snapshot
            if int(item['camera']) == camera and item['observation']['row'] is not None
        ]
        streams.append(np.array(rows, dtype=float).reshape(-1, 3))
    return streams


def _receive_prediction(fit, table_hit, streams, cameras, config):
    """Apply the receiving policy to a fit; return its prediction and audit."""
    from ping_pong_sim.control.bounce_receive import (
        rebound_prediction,
        correct_sparse_rebound,
        _next_surface_time,
    )

    fit, receive = rebound_prediction(
        fit, table_hit, config.receiving_side, config.hit_time_s, config.surfaces
    )
    if not receive['confirmed']:
        fit, correction = correct_sparse_rebound(
            fit, table_hit, streams, [camera.observer for camera in cameras]
        )
        receive['correction'] = correction
        if correction['observations']:
            receive['source'] = correction['source']
            receive['valid_until_s'] = _next_surface_time(fit, config.hit_time_s)
            receive['state'] = dict(
                position=fit.position.tolist(),
                velocity=fit.velocity.tolist(),
                spin=fit.spin.tolist(),
                epoch_s=fit.epoch - 1,
            )
    return fit, receive


def _flight_summary(fit, table_hit, streams, cameras, config, physical):
    """Freeze the fitted policy curve and export fields for one solver result."""
    original_fit = fit
    receive = None
    if physical and config.receive_after_bounce:
        fit, receive = _receive_prediction(fit, table_hit, streams, cameras, config)
    # A precomputed policy curve allows causal dispatch after variable runtime.
    curve_end = 1 + config.hit_time_s
    if (
        receive is None
        and table_hit is not None
        and table_hit.get('segment') != 'post'
        and table_hit.get('window_s')
    ):
        curve_end = min(curve_end, table_hit['window_s'][0])
    grid = np.linspace(fit.epoch, max(fit.epoch, curve_end), 451)
    points = fit.predict(grid)
    if not np.isfinite(points).all():
        raise ValueError('nonfinite fitted curve')
    result = dict(
        status=original_fit.status,
        retained=[len(stream) for stream in streams],
        estimator=dict(
            angular_rms_rad=original_fit.angular_rms_rad, evaluations=original_fit.evaluations
        ),
        curve_times_s=(grid - 1).tolist(),
        curve_world=points.tolist(),
        table_hit=table_hit,
        blocks_previous_plan=curve_end < 1 + config.hit_time_s,
    )
    if physical:
        result['_fit'] = fit
        result['return_plan'] = None
    if receive is not None:
        result['receive'] = receive
        if not receive['confirmed']:
            # The curve above starts at the bounce; keep the fit that leads up to it.
            result['incoming_state'] = dict(
                position=original_fit.position.tolist(),
                velocity=original_fit.velocity.tolist(),
                spin=original_fit.spin.tolist(),
                epoch_s=original_fit.epoch - 1,
            )
    result['provisional'] = bool(original_fit.evaluations.get('provisional'))
    return result


def controller_callbacks(cameras, config, physical, target):
    table_hit_detector = None
    refresh = None
    if physical:
        from ping_pong_sim.estimation.table_hit_detection import TableHitDetector
        from ping_pong_sim.control.estimation_refresh import EstimationRefresh

        if config.estimator_refresh and config.scheduler == 'concurrent':
            refresh = EstimationRefresh()
        table_hit_detector = TableHitDetector(
            refresh_check=None if refresh is None else refresh.should_interrupt,
            rail_loops=config.rail_loops,
            require_confirmation=not config.receive_after_bounce,
        )

    def detect(capture):
        camera = capture['camera']
        wall, cpu = perf_counter(), thread_time()
        obs = frame_to_bearing(
            capture['payload'],
            1 + capture['capture_s'] - cameras[camera].observer.clock_offset_s,
            cameras[camera],
        )
        duration, cpu_s = perf_counter() - wall, thread_time() - cpu
        value = dict(
            camera=camera,
            capture_s=capture['capture_s'],
            row=obs.row,
            detection=asdict(obs.detection),
            measured_wall_s=duration,
            measured_cpu_s=cpu_s,
        )
        return value, duration

    flight_result = partial(_flight_summary, cameras=cameras, config=config, physical=physical)

    def solve(snapshot, emit=None):
        streams = _observation_streams(snapshot)
        if min(map(len, streams)) < 2:
            return None
        wall, cpu = perf_counter(), thread_time()
        stages = []
        try:
            table_hit = None
            if table_hit_detector is not None:
                table_hit_detector.iteration_callback = (
                    None
                    if emit is None
                    else lambda candidate, audit: emit(flight_result(candidate, audit, streams))
                )
            if table_hit_detector is None:
                fit = estimate(
                    streams,
                    [c.observer for c in cameras],
                    angular_sigma_rad=0.0015,
                    spin_sigma_rad_s=100.0,
                )
            else:
                fit, table_hit = table_hit_detector.update(streams, [c.observer for c in cameras])
            if (
                fit is None
                and config.receive_after_bounce
                and table_hit is not None
                and table_hit.get('status') == 'suspected'
                and table_hit_detector.prefit is not None
            ):
                # Keep preparing from the frozen accepted prefit during the
                # observation quarantine; missing confirmation does not block commitment.
                fit = table_hit_detector.prefit
            if fit is None:
                duration = perf_counter() - wall
                return dict(
                    status='table_hit_waiting',
                    retained=[len(s) for s in streams],
                    curve_times_s=[],
                    curve_world=[],
                    return_plan=None,
                    table_hit=table_hit,
                    blocks_previous_plan=True,
                    measured_wall_s=duration,
                    measured_cpu_s=thread_time() - cpu,
                    processing_stages=[
                        dict(stage='incoming_estimation', start_offset_s=0.0, end_offset_s=duration)
                    ],
                ), duration
            result = flight_result(fit, table_hit, streams)
            estimate_end = perf_counter() - wall
            stages.append(
                dict(stage='incoming_estimation', start_offset_s=0.0, end_offset_s=estimate_end)
            )
            if physical and not config.receive_after_bounce:
                result['_fit'] = fit
                result['return_plan'] = None
        except FlightStepPending as exc:
            # A usable numerical iterate is not a completed detector owner.
            # Re-enter the detector on the next immutable scheduler snapshot.
            if exc.candidate is not None:
                result = flight_result(exc.candidate, exc.audit, streams)
            else:
                result = dict(
                    status='flight_step_pending',
                    retained=[len(s) for s in streams],
                    curve_times_s=[],
                    curve_world=[],
                    return_plan=None,
                    rail_publish=False,
                )
            result.update(rail_continue=True, optimizer_converged=False)
        except EstimationInterrupted as exc:
            refresh.interrupted(exc)
            return None, perf_counter() - wall
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            # A failed solve still consumes its measured runtime, but cannot command.
            result = dict(
                status='fit_failed',
                retained=[len(s) for s in streams],
                curve_times_s=[],
                curve_world=[],
                error=str(exc),
            )
        duration = perf_counter() - wall
        if not stages:
            stages.append(
                dict(stage='incoming_estimation', start_offset_s=0.0, end_offset_s=duration)
            )
        if physical and result['status'] == 'fit_failed':
            result.update(blocks_previous_plan=True, return_plan=None)
        stages[-1]['end_offset_s'] = duration
        result.update(
            measured_wall_s=duration, measured_cpu_s=thread_time() - cpu, processing_stages=stages
        )
        return result, duration

    incumbent = None
    incumbent_segment = None
    from ping_pong_sim.estimation.table_hit_detection import FlightStepPending
    from ping_pong_sim.planning.return_planning import ReturnStepSession

    return_steps = ReturnStepSession()

    def plan(result, emit=None):
        nonlocal incumbent, incumbent_segment
        from ping_pong_sim.planning.return_planning import plan_return

        fit = result.get('_fit') if config.rail_loops else result.pop('_fit', None)
        segment = (
            (result.get('table_hit') or {}).get('segment'),
            None if fit is None else fit.epoch,
            result.get('plan_epoch'),
        )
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

            if config.rail_loops:
                if fit is not None and not result.get('blocks_previous_plan'):
                    result['return_plan'], result['rail_continue'] = return_steps.step(
                        fit,
                        config.hit_time_s,
                        target,
                        segment=segment,
                        source=result['rail_source_revision'],
                    )
                    result['provisional'] = True
                else:
                    return_steps.incumbent = None
                    result.update(return_plan=None, rail_continue=False)
            else:
                options = (
                    {}
                    if emit is None
                    else dict(on_feasible_candidate=candidate, warm_start=incumbent)
                )
                if config.surfaces != 'mujoco':
                    options['surfaces'] = config.surfaces
                deadline = config.hit_time_s
                if (
                    config.receive_after_bounce
                    and fit is not None
                    and not result.get('blocks_previous_plan')
                ):
                    from ping_pong_sim.control.bounce_receive import choose_interception

                    deadline = choose_interception(
                        fit,
                        result['receive'],
                        config,
                        result.pop('_planning_dispatch_s', 0.0),
                        result.pop('_planning_allowance_s', 0.04),
                    )
                    result['receive']['hit_time_s'] = deadline
                result['return_plan'] = (
                    plan_return(fit, deadline, target, **options)
                    if fit is not None and not result.get('blocks_previous_plan')
                    else None
                )
            if emit is not None and result['return_plan'] is not None:
                incumbent = result['return_plan']
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            result.update(status='plan_failed', return_plan=None, error=str(exc))
        duration = perf_counter() - wall
        result.update(
            measured_wall_s=duration,
            measured_cpu_s=thread_time() - cpu,
            processing_stages=[dict(stage='return_hit', start_offset_s=0.0, end_offset_s=duration)],
        )
        return result, duration

    return dict(detect=detect, solve=solve, plan=plan, refresh=refresh)
