"""Continuous worker ownership and observed Linux priorities, not performance claims."""
from threading import Event,get_native_id
from time import sleep
import os
import pytest
from ping_pong_sim.virtual_time import TimingConfig,run_pipeline
from ping_pong_sim.gradient_pipeline import run_gradient


def config(**kwargs):
    values=dict(gradient_rails=True,delivery_ms=0.,jitter_ms=0.,hit_time_s=.32,command_ms=230.,reaction_ms=10.)
    values.update(kwargs)
    return TimingConfig(**values)


def captures():
    return [dict(id='a',camera=0,capture_s=0.),dict(id='b',camera=1,capture_s=.01)]


def test_workers_continue_without_new_input_or_convergence_resubmission():
    def solve(rows):
        sleep(.001)
        return {'rail_publish':False,'optimizer_converged':True},0.
    out=run_pipeline(captures()[:1],config(),lambda c:({},0.),solve,realtime=True,plan=lambda x:None)
    steps=[j for j in out['jobs'] if j.get('worker_owned_iteration')]
    assert len(steps)>16
    assert out['metrics']['gradient_worker_submissions']==2
    assert len({j['native_thread_id'] for j in steps})==1
    assert all(j['read_revision']==1 for j in steps)
    assert out['metrics']['rail_budget_stops']==0


def test_next_boundary_adopts_new_full_history_without_discarding_state():
    started,detected=Event(),Event();seen=[];candidate=[0]
    def detect(c):
        if c['id']=='b':
            assert started.wait(2);detected.set()
        return {},0.
    def solve(rows):
        seen.append(([o['id'] for o in rows],candidate[0]));candidate[0]+=1
        if len(seen)==1:
            started.set();assert detected.wait(2);sleep(.02)
        return {'rail_publish':False,'rail_wait_for_input':len(rows)==2},0.
    out=run_gradient(captures(),config(),detect,solve,7,realtime=True,plan=lambda x:None)
    assert seen==[(['a'],0),(['a','b'],1)]
    assert out['metrics']['detections_completed']==2


def test_actual_thread_nice_order_and_main_thread_unmodified():
    before=os.getpriority(os.PRIO_PROCESS,get_native_id())
    def solve(rows):
        return {'rail_wait_for_input':True},0.
    out=run_gradient(captures()[:1],config(),lambda c:({},0.),solve,7,realtime=True,
        plan=lambda x:({'return_plan':{},'rail_wait_for_input':True},0.))
    observed=out['execution']['priority']['observed']
    assert observed['perception']['nice']<observed['estimation']['nice']<observed['solver']['nice']
    assert len({v['native_thread_id'] for v in observed.values()})==3
    assert os.getpriority(os.PRIO_PROCESS,get_native_id())==before


def test_charged_steps_do_not_overlap_even_when_worker_continues():
    out=run_gradient(captures()[:1],config(solver_extra_ms=5),lambda c:({},0.),
        lambda rows:({'rail_wait_for_input':True},0.),7,realtime=True,
        plan=lambda x:({'return_plan':{},'rail_publish':False},.012))
    steps=[j for j in out['jobs'] if 'solver_start_s' in j]
    assert len(steps)>2
    assert all(b['solver_start_s']>=a['solver_end_s'] for a,b in zip(steps,steps[1:]))


def test_missing_input_waits_without_busy_restarting():
    out=run_gradient(captures()[:1],config(),lambda c:({},0.),lambda rows:None,7,
        realtime=True,plan=lambda x:None)
    assert out['metrics']['gradient_steps']==1


def test_worker_exception_wakes_peer_and_propagates():
    def fail(rows):raise RuntimeError('deliberate gradient failure')
    with pytest.raises(RuntimeError,match='deliberate gradient failure'):
        run_gradient(captures()[:1],config(),lambda c:({},0.),fail,7,realtime=True,plan=lambda x:None)


def test_priority_setup_failure_is_not_silent_equal_priority_fallback(monkeypatch):
    def fail(*args):raise PermissionError('priority denied')
    monkeypatch.setattr(os,'setpriority',fail)
    with pytest.raises(PermissionError,match='priority denied'):
        run_gradient(captures()[:1],config(),lambda c:({},0.),lambda rows:None,7,realtime=True,plan=lambda x:None)


def test_config_default_off_and_experiments_mutually_exclusive():
    assert not TimingConfig().gradient_rails
    for other in ('anytime','rail_loops','estimator_refresh'):
        with pytest.raises(ValueError):TimingConfig(gradient_rails=True,**{other:True})


@pytest.mark.parametrize('hold',[False,True])
def test_new_fit_during_return_step_keeps_best_so_far_unless_safety_hold(hold):
    planning,newfit=Event(),Event();seen=[]
    def solve(rows):
        if len(rows)==2:
            assert planning.wait(2);newfit.set()
        return {'n':len(rows),'blocks_previous_plan':hold and len(rows)==2,'rail_wait_for_input':True},0.
    def plan(value):
        seen.append(value['n'])
        if value['n']==1:
            planning.set();assert newfit.wait(2);sleep(.02)
        return dict(value,return_plan=None if value.get('blocks_previous_plan') else {'ok':True},rail_wait_for_input=True),0.
    out=run_gradient(captures(),config(),lambda c:({},0.),solve,7,realtime=True,plan=plan)
    plans=[u for u in out['updates'] if u['result'].get('return_plan')]
    if hold:
        assert not plans
        assert any(j['status']=='invalidated_by_segment_hold' for j in out['jobs'])
    else:
        assert any(u['result']['n']==1 for u in plans)
        assert seen==[1,2]
        assert any(j.get('newer_upstream_at_completion') for j in out['jobs'])


def test_flight_result_not_discarded_when_frame_arrives_during_gradient_step():
    started,detected=Event(),Event()
    def detect(c):
        if c['id']=='b':
            assert started.wait(2);detected.set()
        return {},0.
    def solve(rows):
        if len(rows)==1:
            started.set();assert detected.wait(2);sleep(.02)
        return {'n':len(rows),'rail_wait_for_input':True},0.
    out=run_gradient(captures(),config(),detect,solve,7,realtime=True,
        plan=lambda x:(dict(x,return_plan={'ok':True},rail_wait_for_input=True),0.))
    assert [e['observation_version'] for e in out['estimates']]==[1,2]
    assert any(j.get('newer_upstream_at_completion') for j in out['jobs'] if 'estimation_start_s' in j)
