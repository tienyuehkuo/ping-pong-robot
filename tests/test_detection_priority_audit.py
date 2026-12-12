from ping_pong_sim.experiments.detection_priority_audit import detection_summary, distribution


def test_latency_components_include_queue_and_worker_time_separately():
    jobs = [dict(id='a', capture_s=.1, arrival_s=.12, detection_start_s=.15, detection_end_s=.18)]
    out = detection_summary(jobs, [dict(id='a', measured_wall_s=.01, measured_cpu_s=.004)])
    assert abs(out['queue_s']['median_s']-.03) < 1e-12
    assert abs(out['arrival_to_completion_s']['median_s']-.06) < 1e-12
    assert abs(out['capture_to_completion_s']['median_s']-.08) < 1e-12
    assert out['worker_wall_s']['median_s'] == .01
    assert out['worker_cpu_s']['median_s'] == .004


def test_empty_and_nearest_rank_percentile():
    assert distribution([])['median_s'] is None
    assert distribution(list(range(20)))['p95_s'] == 18
