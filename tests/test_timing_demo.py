import json
import os
from dataclasses import replace
from http.server import ThreadingHTTPServer
from threading import Thread
from urllib.error import HTTPError
from urllib.request import urlopen
import numpy as np
import pytest
from ping_pong_sim.demos import timing_demo as demo
from ping_pong_sim.virtual_time import TimingConfig


def test_policy_comparison_uses_same_curve_and_execution_time():
    result = dict(curve_times_s=[0., .45], curve_world=[[0, 0, 0], [4.5, 0, 0]])
    update = dict(result=result, effective_s=.2, latest_capture_s=.1)
    aware, ignored = demo.plan_points(update, .45)
    np.testing.assert_allclose(aware, [4.5, 0, 0])
    np.testing.assert_allclose(ignored, [3.5, 0, 0])
    update['effective_s'] = update['latest_capture_s']
    assert demo.plan_points(update, .45)[0] == demo.plan_points(update, .45)[1]
    update['effective_s'] = .8
    assert demo.plan_points(update, .45)[1] is None


def test_config_validation_before_render_and_api(monkeypatch):
    monkeypatch.setattr(demo, 'make_batch', lambda *args: (dict(events=[], captures=[], timing={}, summary={}), {}))
    state = demo.Demo()
    server = ThreadingHTTPServer(('127.0.0.1', 0), demo.handler(state, 'timing_demo.html', demo.generate_query))
    thread = Thread(target=server.serve_forever, daemon=True); thread.start()
    root = f'http://127.0.0.1:{server.server_port}'
    try:
        assert b'Latency-aware' in urlopen(root+'/').read()
        assert json.load(urlopen(root+'/generate?delivery_ms=30&queue_policy=fifo'))['revision'] == 1
        for q in ('delivery_ms=nan', 'delivery_ms=-1', 'queue_policy=other', 'hit_time_s=.9'):
            with pytest.raises(HTTPError) as exc:
                urlopen(root+'/generate?'+q)
            assert exc.value.code == 400
    finally:
        server.shutdown(); server.server_close(); thread.join()


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_native_timing_demo_and_expired_plan(monkeypatch):
    captured = demo.render_case(20261207, 0)
    monkeypatch.setattr(demo, 'render_case', lambda *args: captured)
    # Native views render actual independent simulation; no substitution of fit paths.
    cfg = TimingConfig(delivery_ms=20, jitter_ms=5, command_ms=5, reaction_ms=10)
    batch, assets = demo.make_batch(config=cfg)
    assert len(batch['events']) == 61
    assert batch['summary']['plan_available']
    assert batch['summary']['compensated_contact_error_m'] < .15
    assert batch['summary']['ignored_contact_error_m'] > batch['summary']['compensated_contact_error_m']
    deliveries = {d['id']: d for d in batch['deliveries']}
    detections = {j['id']: j for j in batch['jobs'] if 'detection_end_s' in j}
    assert batch['scheduler_execution']['backend']=='threaded'
    assert batch['timing']['queue_policy']=='fifo'
    assert batch['summary']['scheduler']['queue_dropped']==0
    assert batch['summary']['scheduler']['stale_dropped']==0
    assert sorted(j['id'] for j in batch['jobs'] if 'detection_end_s' in j)==sorted(d['id'] for d in batch['deliveries'])
    for j in detections.values():
        assert j['detection_start_s'] >= deliveries[j['id']]['arrival_s']
    for j in batch['jobs']:
        if j.get('processing_stages'):
            stages=j['processing_stages']
            assert [s['stage'] for s in stages]==['incoming_estimation']
            assert stages[0]['start_offset_s']==0
            assert stages[0]['end_offset_s']<=j['solver_end_s']-j['solver_start_s']+1e-6
            assert all(detections[cid]['detection_end_s'] <= j['solver_start_s']+1e-10 for cid in j['consumed_capture_ids'])
    for event in batch['events']:
        assert all(d is None or d['arrival_s'] <= event['time_s']+1e-10 for d in event['delivered'])
        assert 0 <= event['queued'] <= len(batch['deliveries'])
        if event['active_update'] is not None:
            assert any(u['id'] == event['active_update'] and u['effective_s'] <= event['time_s']+1e-10 for u in batch['updates'])
    assert assets[(2, 0, False)] != assets[(2, 60, False)]
    assert assets[(2, 60, False)] != assets[(3, 60, False)]
    json.dumps(batch, allow_nan=False)
    late, _ = demo.make_batch(config=replace(cfg, command_ms=500))
    assert not late['summary']['plan_available']
    assert late['summary']['compensated_contact_error_m'] is None
    assert late['summary']['scheduler']['updates_expired'] > 0
    assert all(e['aware_point'] is None for e in late['events'])


def test_physical_response_exports_scheduler_handoffs_without_reconstruction():
    import ast
    import inspect
    from ping_pong_sim.demos.closed_loop_demo import finish_physical
    tree=ast.parse(inspect.getsource(finish_physical))
    response=next(n.value.elts[0] for n in ast.walk(tree)
                  if isinstance(n,ast.Return) and isinstance(n.value,ast.Tuple))
    value=next(k.value for k in response.keywords if k.arg=='handoffs')
    code=compile(ast.Expression(value),'<handoff export>','eval')
    recorded=[dict(id='image:a',source='image',destination='incoming_estimation',available_s=.02)]
    assert eval(code,{'pipeline':{'handoffs':recorded}}) is recorded
    assert eval(code,{'pipeline':{}})==[]
