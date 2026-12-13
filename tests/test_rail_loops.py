"""Bounded rail units; synchronization fixtures are not throughput benchmarks."""
from dataclasses import replace
from importlib.resources import files
import json
from pathlib import Path
from threading import Event
from time import sleep
from types import SimpleNamespace
import numpy as np
import pytest
from ping_pong_sim.virtual_time import TimingConfig, run_pipeline, timing_query_values


def config(**kwargs):
    return TimingConfig(rail_loops=True, delivery_ms=0., jitter_ms=0., **kwargs)


def recording():
    from ping_pong_sim.multiview_bearing import Observer
    data = json.loads((Path(__file__).parent/'fixtures/bootstrap-case22.json').read_text())
    observers = [Observer(**o) for o in data['observers']]
    streams = [np.asarray([d['row'] for d in data['detections'] if d['camera']==c]) for c in range(2)]
    prefix = [np.asarray([d['row'] for d in data['detections'][:9] if d['camera']==c]) for c in range(2)]
    return streams, observers, prefix


def test_next_flight_step_adopts_arrivals_during_old_step_and_retains_history():
    started, detected = Event(), Event()
    inputs = []
    def detect(c):
        if c['id']=='b':
            assert started.wait(2)
            detected.set()
        return {'id':c['id']}, 0.
    def solve(rows):
        inputs.append([r['id'] for r in rows])
        if len(inputs)==1:
            started.set()
            assert detected.wait(2)
        return {'n':len(rows), 'rail_continue':len(inputs)==1}, 0.
    result = run_pipeline([dict(id='a',camera=0,capture_s=0.),dict(id='b',camera=1,capture_s=.01)],
        config(), detect, solve, realtime=True, plan=lambda x:(dict(x,rail_continue=False),0.))
    assert inputs==[['a'],['a','b']]
    assert [r['id'] for r in result['observations']]==['a','b']
    jobs=[j for j in result['jobs'] if 'estimation_start_s' in j]
    assert [j['source_revision'] for j in jobs]==[1,2]
    assert [j['rail_step'] for j in jobs]==[1,2]
    assert result['metrics']['queue_dropped']==0


def test_early_downstream_handoff_before_flight_loop_finishes():
    planning = Event()
    calls = []
    def solve(rows):
        calls.append(len(rows))
        if len(calls)==2:
            assert planning.wait(2), 'downstream waited for whole multi-step flight solve'
            sleep(.015)
        return {'phase':len(calls), 'rail_continue':len(calls)==1}, 0.
    def plan(value):
        planning.set()
        return dict(value,rail_continue=False),0.
    out=run_pipeline([dict(id='a',camera=0,capture_s=0.)],config(),
        lambda c:(c['id'],0.),solve,realtime=True,plan=plan)
    final=next(j for j in out['jobs'] if j['id']=='estimate:2')
    first_plan=next(j for j in out['jobs'] if 'solver_start_s' in j)
    assert first_plan['solver_start_s'] < final['estimation_end_s']
    assert calls==[1,1]
    assert out['updates']


def test_return_boundary_adopts_new_fit_and_rejects_stale_solution():
    planning, newer = Event(), Event()
    sources=[]
    def solve(rows):
        if len(rows)==2:
            assert planning.wait(2)
            newer.set()
        return {'n':len(rows)},0.
    def plan(value):
        sources.append(value['n'])
        if value['n']==1:
            planning.set()
            assert newer.wait(2)
            sleep(.02)
        return dict(value, return_plan={'valid':True}, rail_continue=False),0.
    out=run_pipeline([dict(id='a',camera=0,capture_s=0.),dict(id='b',camera=1,capture_s=.01)],
        config(),lambda c:(c['id'],0.),solve,realtime=True,plan=plan)
    assert sources==[1,2]
    assert all(u['result']['n']==2 for u in out['updates'])
    rejected=next(j for j in out['jobs'] if j.get('rejected_candidate'))
    assert rejected['rejected_candidate']['had_feasible_plan']
    assert rejected['rejected_candidate']['newest_revision'] > rejected['estimate_revision']


def test_finite_drain_without_new_input_and_lossless_frame_fifo():
    out=run_pipeline([dict(id='a',camera=0,capture_s=0.)],config(),lambda c:(c['id'],0.),
        lambda rows:({'rail_continue':True},0.),realtime=True,
        plan=lambda x:(dict(x,rail_continue=False),0.))
    assert out['metrics']['estimates_completed']==16
    assert out['metrics']['rail_budget_stops']>=1
    assert len(out['observations'])==1
    assert len([t for t in out['trace'] if t['stage']=='estimation'])==16


def test_unusable_pending_flight_step_does_not_publish_hold_or_supersede():
    calls = [0]
    def solve(rows):
        calls[0] += 1
        if calls[0] == 1:
            return {'value': 1, 'rail_continue': True}, 0.
        return {'status': 'flight_step_pending', 'rail_publish': False, 'rail_continue': False}, 0.
    out = run_pipeline([dict(id='a', camera=0, capture_s=0.)], config(), lambda c: (c['id'], 0.),
        solve, realtime=True, plan=lambda x: (dict(x, return_plan={'ok': True}, rail_continue=False), 0.))
    assert len(out['estimates']) == 1
    assert len(out['updates']) == 1
    assert out['updates'][0]['result']['value'] == 1
    assert out['metrics']['superseded_solutions'] == 0


def test_persistent_rails_is_distinct_default_off_mode():
    from ping_pong_sim.virtual_time import _validate
    from ping_pong_sim.demos.lab_app import configuration
    assert TimingConfig().persistent_rails is False
    assert timing_query_values({'persistent_rails':['true']}) == {'persistent_rails': True}
    assert configuration({'persistent_rails':['1']})['timing']['persistent_rails'] is True
    _validate(TimingConfig(persistent_rails=True, protect_detection=True))
    for kwargs in ({'rail_loops': True, 'persistent_rails': True},
                   {'persistent_rails': True, 'anytime': True},
                   {'persistent_rails': True, 'estimator_refresh': True},
                   {'persistent_rails': True, 'scheduler': 'serial'}):
        with pytest.raises(ValueError):
            TimingConfig(**kwargs)
    with pytest.raises(ValueError):
        run_pipeline([], TimingConfig(persistent_rails=True), plan=lambda x: (x, 0.))


def test_loop_work_stops_at_deadline_but_detection_drains():
    captures=[dict(id=str(i),camera=0,capture_s=i*.002) for i in range(3)]
    out=run_pipeline(captures,config(),lambda c:(c['id'],0.),
        lambda rows:({'rail_continue':True},.46),realtime=True,plan=lambda x:(x,0.))
    assert len(out['observations'])==3
    assert out['metrics']['estimates_completed']==1
    assert out['metrics']['rail_deadline_stops']>=1
    assert out['metrics']['estimation_busy_s']>=.46


def test_native_flight_slices_retain_x_and_snapshot_best(monkeypatch):
    from ping_pong_sim import multiview_bearing as mv
    streams, observers, _=recording()
    checkpoints=[]
    objectives=[]
    real=mv.least_squares
    expected=[None]
    def inspect(fun,x0,**kwargs):
        if expected[0] is not None:
            np.testing.assert_array_equal(x0,expected[0])
        assert callable(kwargs['callback'])
        return real(fun,x0,**kwargs)
    monkeypatch.setattr(mv,'least_squares',inspect)
    checkpoint=None
    for _ in range(3):
        fit=mv.estimate(streams,observers,spin_sigma_rad_s=100.,step_iterations=1,checkpoint=checkpoint)
        assert fit.evaluations['iterations']<=1
        if not fit.evaluations['optimizer_converged']:
            assert fit.status=='not_converged'
        objectives.append(fit.evaluations['snapshot_objective'])
        checkpoint=mv.OptimizationCheckpoint(fit.epoch,fit.aerodynamics,np.r_[fit.position,fit.velocity,fit.spin])
        expected[0]=checkpoint.state
        checkpoints.append(checkpoint)
    assert all(b<=a+1e-10 for a,b in zip(objectives,objectives[1:]))
    assert all(not c.state.flags.writeable for c in checkpoints)
    changed=replace(checkpoint,epoch=checkpoint.epoch+.01)
    expected[0]=None
    fit=mv.estimate(streams,observers,spin_sigma_rad_s=100.,step_iterations=1,checkpoint=changed)
    assert fit.evaluations['initialization']=='transported_interrupted_iterate'
    assert fit.evaluations.get('checkpoint_fallback') is None


def test_nonconverged_detector_step_cannot_take_completed_ownership(monkeypatch):
    import ping_pong_sim.table_hit_detection as th
    streams, observers, prefix=recording()
    detector=th.TableHitDetector(rail_loops=True)
    owner,_=detector.update(prefix,observers)
    assert owner is not None
    rows_before=list(detector._pre_rows)
    provisional=replace(owner,status='not_converged',evaluations=dict(optimizer_converged=False,validation_status='weak_spin'))
    checkpoints=[]
    def step(*args,**kwargs):
        assert kwargs['step_iterations']==1
        assert kwargs['initial_estimate'] is owner
        checkpoints.append(kwargs.get('checkpoint'))
        return provisional
    monkeypatch.setattr(th,'estimate',step)
    for _ in range(2):
        with pytest.raises(th.FlightStepPending) as caught:
            detector.update(streams,observers)
        assert caught.value.candidate is provisional
        assert caught.value.audit['segment']=='pre'
        assert detector.prefit is owner
        assert len(detector._pre_rows)==len(rows_before)
    assert checkpoints[0] is None and checkpoints[1] is not None
    assert len(detector._rows)==17
    # A changed completed owner invalidates the numerical checkpoint.
    new_owner=replace(owner)
    detector.prefit=new_owner
    def inspect(*args,**kwargs):
        assert kwargs.get('checkpoint') is None
        return replace(provisional,evaluations=dict(optimizer_converged=True))
    monkeypatch.setattr(th,'estimate',inspect)
    detector.update(streams,observers)
    assert detector.prefit is new_owner  # invalid/untrusted final fit is not committed


def test_return_session_retains_seed_without_cross_revision_score_comparison(monkeypatch):
    import ping_pong_sim.timing_return as tr
    seen=[]
    costs=iter([.2,.3,.7,.8])
    def solve(fit,deadline,target,**kwargs):
        seen.append(kwargs)
        assert kwargs['search_config'].max_iterations==1
        return dict(predicted_target_error_m=next(costs),solver_status='best_effort',normal=[-1,0,0],surface_velocity=[0,0,0])
    monkeypatch.setattr(tr,'plan_return',solve)
    session=tr.ReturnStepSession()
    first,_=session.step(None,.45,None,segment='pre',source=1)
    second,_=session.step(None,.45,None,segment='pre',source=1)
    refreshed,_=session.step(None,.45,None,segment='pre',source=2)
    post,_=session.step(None,.45,None,segment='post',source=3)
    assert first['predicted_target_error_m']==.2
    assert second['predicted_target_error_m']==.3
    assert refreshed['predicted_target_error_m']==.7  # never compare stale objective
    assert post['predicted_target_error_m']==.8
    assert seen[1]['warm_start'] is not None
    assert seen[2]['warm_start'] is not None  # surface is revalidated against new fit
    assert seen[3]['warm_start'] is None
    assert second['optimizer_converged'] is False


def test_return_candidate_is_retained_but_not_published_when_new_input_fails_validation(monkeypatch):
    import ping_pong_sim.timing_return as tr
    seen=[]
    candidate=dict(predicted_target_error_m=.02, solver_status='target_met',
                   normal=[-1,0,0], surface_velocity=[1,2,3])
    outcomes=iter([candidate, None, dict(candidate, predicted_target_error_m=.01), None])
    def solve(fit, deadline, target, **kwargs):
        seen.append(kwargs.get('warm_start'))
        return next(outcomes)
    monkeypatch.setattr(tr, 'plan_return', solve)
    session=tr.ReturnStepSession()
    first,_=session.step(None,.45,None,segment=('pre',1),source=1)
    invalid,_=session.step(None,.45,None,segment=('pre',1),source=2)
    recovered,_=session.step(None,.45,None,segment=('pre',1),source=3)
    assert first is not None and invalid is None
    assert seen[1] is not None and seen[2] is not None
    assert recovered['predicted_target_error_m']==.01
    # A bounce/segment boundary is an explicit candidate reset.
    session.step(None,.45,None,segment=('post',2),source=4)
    assert seen[3] is None


def test_native_return_slice_uses_one_slsqp_iteration_and_fine_validation(monkeypatch):
    import ping_pong_sim.direct_contact as dc
    from ping_pong_sim.timing_return import ReturnStepSession, ReturnTarget
    real=dc.minimize
    counts=[]
    def inspect(*args,**kwargs):
        counts.append(kwargs['options']['maxiter'])
        return real(*args,**kwargs)
    monkeypatch.setattr(dc,'minimize',inspect)
    fit=SimpleNamespace(position=[.4,.2,1.],velocity=[3.,0.,-1.],spin=[0.,10.,0.],epoch=1.2,dt=.001)
    plan,_=ReturnStepSession().step(fit,.45,ReturnTarget(),segment='pre',source=1)
    assert counts==[1]
    assert plan is not None
    assert plan['quality_source']=='predictor_fine_replay_current_input_fit'
    assert plan['solver_evaluations']<=32
    assert plan['optimizer_converged'] is False


def test_real_query_api_and_ui_wiring():
    from ping_pong_sim.demos.closed_loop_demo import generate_query
    from ping_pong_sim.demos.lab_app import configuration
    assert timing_query_values({'rail_loops':['true']})=={'rail_loops':True}
    assert configuration({'rail_loops':['1']})['timing']['rail_loops'] is True
    class Demo:
        def generate(self,*args):
            assert args[3].rail_loops is True
            return 'called'
    assert generate_query(Demo(),{'rail_loops':['true']})=='called'
    html=files('ping_pong_sim').joinpath('data/closed_loop_demo.html').read_text()
    shell=files('ping_pong_sim').joinpath('data/lab_shell.html').read_text()
    assert 'id="rail_loops"' in html
    assert "'anytime','rail_loops','persistent_rails','target_x'" in html
    assert "'anytime','rail_loops','persistent_rails','target_x'" in shell
    assert "for(const mode of ['rail_loops','persistent_rails','anytime','estimator_refresh','iterative_rails'])" in html
    assert 'id="iterative_rails"' in html
    for kwargs in ({'anytime':True},{'estimator_refresh':True},{'scheduler':'serial'}):
        with pytest.raises(ValueError): config(**kwargs)
    with pytest.raises(ValueError): TimingConfig(rail_loops=1)
    with pytest.raises(ValueError): timing_query_values({'rail_loops':['yes']})
    with pytest.raises(ValueError): run_pipeline([],config(),realtime=False,plan=lambda x:x)
    with pytest.raises(ValueError): run_pipeline([],config(),realtime=True)


def test_iterative_rails_worker_reads_latest_full_input_at_next_boundary():
    from threading import Event
    from time import sleep
    started, release = Event(), Event()
    seen=[]
    def detect(capture):
        if capture['id']=='b':
            assert started.wait(2)
            release.set()
        return capture['id'], 0.
    def estimate(rows):
        seen.append([o['id'] for o in rows])
        if len(seen)==1:
            started.set()
            assert release.wait(2)
            return {'rail_continue': True}, 0.
        return {'rail_continue': False, 'value': [o['id'] for o in rows]}, 0.
    cfg=TimingConfig(iterative_rails=True, delivery_ms=0., jitter_ms=0.)
    out=run_pipeline([dict(id='a',camera=0,capture_s=0.),dict(id='b',camera=1,capture_s=.01)],
        cfg, detect, estimate, realtime=True, plan=lambda x:(x,0.))
    # release is signaled inside detect, before scheduler acceptance. A step
    # can legitimately read revision 1 again before revision 2 is available.
    assert seen[0]==['a'] and seen[-1]==['a','b']
    assert out['metrics']['iterative_worker_submissions']==2
    assert out['metrics']['iterative_steps']>=2
    adopted=next(j for j in out['jobs'] if j.get('worker_owned_iteration') and j.get('source_revision')==2)
    assert adopted['read_revision']==2
    assert adopted['consumed_capture_ids']==['a','b']


def test_iterative_rails_config_is_distinct_and_default_off():
    from ping_pong_sim.virtual_time import _validate
    assert TimingConfig().iterative_rails is False
    assert timing_query_values({'iterative_rails':['true']})=={'iterative_rails':True}
    _validate(TimingConfig(iterative_rails=True, protect_detection=True))
    for kwargs in ({'rail_loops':True,'iterative_rails':True},
                   {'iterative_rails':True,'persistent_rails':True},
                   {'iterative_rails':True,'anytime':True},
                   {'iterative_rails':True,'scheduler':'serial'}):
        with pytest.raises(ValueError): TimingConfig(**kwargs)


def test_iterative_detector_bootstrap_uses_single_public_optimizer_step(monkeypatch):
    import ping_pong_sim.table_hit_detection as th
    streams, observers, _=recording()
    detector=th.TableHitDetector(rail_loops=True, iterative_bootstrap=True)
    real=th.estimate
    calls=[]
    def one_step(*args, **kwargs):
        calls.append(kwargs.get('step_iterations'))
        assert kwargs.get('step_iterations')==1
        return real(*args, **kwargs)
    monkeypatch.setattr(th,'estimate',one_step)
    try:
        detector._fit([(camera,row) for camera,stream in enumerate(streams) for row in stream], observers)
    except (th.FlightStepPending, ValueError):
        pass
    assert calls and calls[0]==1
    assert detector.prefit is None  # unfinished bootstrap has not acquired ownership


def test_iterative_bootstrap_attempts_only_one_prefix_per_update(monkeypatch):
    import ping_pong_sim.table_hit_detection as th
    streams, observers, _ = recording()
    detector = th.TableHitDetector(rail_loops=True, iterative_bootstrap=True)
    calls=[]
    def fail_one_prefix(rows, observers, previous=None):
        calls.append(len(rows))
        raise ValueError('bounded prefix did not converge')
    monkeypatch.setattr(detector, '_fit', fail_one_prefix)
    detector.update(streams, observers)
    assert len(calls) == 1
    assert detector.prefit is None
    # The next call may advance to another prefix, but never fit multiple
    # prefixes within the same worker-owned numerical step.
    detector.update(streams, observers)
    assert len(calls) == 2


def test_return_step_uses_latest_unaccepted_optimizer_iterate_as_seed(monkeypatch):
    import numpy as np
    import ping_pong_sim.timing_return as tr
    from types import SimpleNamespace
    session=tr.ReturnStepSession()
    surface=SimpleNamespace(normal=np.array([0.,0.,1.]), point_velocity=np.array([1.,2.,3.]))
    seeds=[]
    def unfinished(*args, warm_start=None, on_search_iterate=None, **kwargs):
        seeds.append(warm_start)
        if on_search_iterate:
            on_search_iterate(surface)
        return None
    monkeypatch.setattr(tr, 'plan_return', unfinished)
    fit=object(); target=object()
    session.step(fit,.4,target,segment=('pre',),source=1)
    session.step(fit,.4,target,segment=('pre',),source=2)
    assert seeds[0] is None
    assert seeds[1]['normal']==[0.,0.,1.]
    assert seeds[1]['surface_velocity']==[1.,2.,3.]
