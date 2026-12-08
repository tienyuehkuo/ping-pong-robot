import pytest

from ping_pong_sim.virtual_time import TimingConfig, run_pipeline


def caps(times, camera="cam"):
    return [{"id": str(i), "camera": camera, "capture_s": t, "payload": i}
            for i, t in enumerate(times)]


def test_callback_snapshot_never_contains_future_and_cpu_busy_queues():
    seen = []
    def detect(c):
        seen.append(("detect", c["id"]))
        return (c["payload"], .1)
    def solve(obs):
        seen.append(("solve", [x["id"] for x in obs]))
        return (len(obs), .2)
    out = run_pipeline(caps([0, .05, .1, .15]), TimingConfig(delivery_ms=0, jitter_ms=0),
                       detect, solve)
    assert seen[0] == ("detect", "0")
    assert seen[1] == ("solve", ["0"])
    assert all(len(ids) <= 4 for kind, ids in seen if kind == "solve")
    for update in out["updates"]:
        assert all(int(cid) * .05 <= update["available_s"] + 1e-12
                   for cid in update["consumed_capture_ids"])
    assert any(j.get("status") == "superseded_pending" for j in out["jobs"])


def test_latest_and_fifo_queue_policies():
    data = caps([0, .02, .04, .06])
    fn = lambda c: (c["id"], .1)
    solve = lambda obs: (obs[-1]["observation"], 0)
    latest = run_pipeline(data, TimingConfig(delivery_ms=0, jitter_ms=0, queue_policy="latest"), fn, solve)
    fifo = run_pipeline(data, TimingConfig(delivery_ms=0, jitter_ms=0, queue_policy="fifo"), fn, solve)
    latest_done = [j["id"] for j in latest["jobs"] if "detection_start_s" in j]
    fifo_done = [j["id"] for j in fifo["jobs"] if "detection_start_s" in j]
    assert len(latest_done) < len(fifo_done)
    assert fifo_done == ["0", "1", "2", "3"]


def test_delivery_is_clamped_in_capture_order_per_camera_and_seeded():
    data = caps([0, .01, .02])
    cfg = TimingConfig(delivery_ms=0, jitter_ms=100)
    a = run_pipeline(data, cfg, seed=8)
    b = run_pipeline(data, cfg, seed=8)
    assert a["trace"] == b["trace"]
    starts = [x["start_s"] for x in a["trace"] if x["stage"] == "detection"]
    assert starts == sorted(starts)


def test_deadline_and_command_reaction_delays():
    out = run_pipeline(caps([0]), TimingConfig(delivery_ms=0, jitter_ms=0,
        command_ms=10, reaction_ms=20, hit_time_s=.32),
        lambda c: (c["id"], .1), lambda obs: ("state", .2))
    u = out["updates"][0]
    assert u["available_s"] == pytest.approx(.3)
    assert u["effective_s"] == pytest.approx(.33)
    assert u["expired"] and not u["activated"]
    assert out["metrics"]["updates_expired"] == 1


def test_zero_latency_and_computation_duration_are_one_to_one():
    out = run_pipeline(caps([.1]), TimingConfig(delivery_ms=0, jitter_ms=0,
        command_ms=0, reaction_ms=0), lambda c: ("x", .123), lambda obs: ("y", .234))
    stages = {x["stage"]: x for x in out["trace"]}
    assert stages["detection"]["end_s"] - stages["detection"]["start_s"] == pytest.approx(.123)
    assert stages["solver"]["end_s"] - stages["solver"]["start_s"] == pytest.approx(.234)
    assert out["updates"][0]["effective_s"] == pytest.approx(out["updates"][0]["available_s"])


def test_invalid_configs_and_durations_rejected():
    with pytest.raises(ValueError):
        run_pipeline([], TimingConfig(jitter_ms=float("nan")))
    with pytest.raises(ValueError):
        run_pipeline([], TimingConfig(hit_time_s=.5))
    with pytest.raises(ValueError):
        run_pipeline(caps([0]), detect=lambda c: (None, -1))


def test_real_reordered_delivery_drops_old_frame_not_invented_arrival():
    data = caps([0, .01, .02, .03, .04, .05])
    cfg = TimingConfig(delivery_ms=80, jitter_ms=80)
    out = run_pipeline(data, cfg, seed=4)
    arrivals = out['deliveries']
    assert any(float(arrivals[i]['capture_s']) > float(arrivals[i+1]['capture_s']) for i in range(len(arrivals)-1))
    assert out['metrics']['stale_dropped'] > 0
    completed = [j for j in out['jobs'] if 'detection_start_s' in j]
    assert all(a['capture_s'] < b['capture_s'] for a, b in zip(completed[:-1], completed[1:]))


def test_long_solve_cannot_consume_frames_arriving_during_it():
    out = run_pipeline(caps([0, .03, .06]), TimingConfig(delivery_ms=0, jitter_ms=0),
                       lambda c: (c['id'], .01), lambda obs: (obs[-1]['id'], .1))
    first = out['updates'][0]
    assert first['consumed_capture_ids'] == ['0']
    assert first['available_s'] == pytest.approx(.11)
    second = out['updates'][1]
    assert second['consumed_capture_ids'] == ['0', '2']


def test_invalid_capture_times_and_duplicate_ids():
    for data in (caps([-1]), caps([float('nan')]), [*caps([0]), *caps([.1])]):
        with pytest.raises(ValueError):
            run_pipeline(data)
