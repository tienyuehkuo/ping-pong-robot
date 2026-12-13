"""Worker-owned next-boundary adoption; synchronization, not performance tests."""
from threading import Event
from time import sleep
from types import SimpleNamespace
import pytest
from ping_pong_sim.iterative_pipeline import run_iterative
from ping_pong_sim.virtual_time import TimingConfig


def config(**kwargs):
    # Direct scheduler test does not depend on optional-mode config wiring.
    base=TimingConfig(delivery_ms=0.,jitter_ms=0.,**kwargs)
    return base


def captures():
    return [dict(id='a',camera=0,capture_s=0.),dict(id='b',camera=1,capture_s=.01)]


def test_worker_next_iteration_reads_full_updated_history_and_keeps_callable_state():
    started, second_detected=Event(),Event()
    seen=[]
    retained=[0]
    def detect(c):
        if c['id']=='b':
            assert started.wait(2)
            second_detected.set()
        return {'id':c['id']},0.
    def solve(rows):
        seen.append(([o['id'] for o in rows],retained[0]))
        retained[0]+=1
        if len(seen)==1:
            started.set();assert second_detected.wait(2);sleep(.02)
        return {'value':retained[0],'rail_continue':len(seen)<3},0.
    out=run_iterative(captures(),config(),detect,solve,7,realtime=True,
        plan=lambda value:(dict(value,return_plan=None,rail_continue=False),0.))
    assert seen==[(['a'],0),(['a','b'],1),(['a','b'],2)]
    assert len(out['observations'])==2
    assert out['metrics']['iterative_worker_submissions']==2
    flight=[j for j in out['jobs'] if 'estimation_start_s' in j]
    assert [j['read_revision'] for j in flight]==[1,2,2]
    assert flight[0]['status']=='rejected_stale_source'
    assert all(j['worker_owned_iteration'] for j in flight)


def test_return_worker_keeps_state_across_superseded_step_and_revalidates_next_input():
    started, newer=Event(),Event()
    seen=[]
    candidate=[10]
    def solve(rows):
        if len(rows)==2:
            assert started.wait(2);newer.set()
        return {'n':len(rows),'rail_continue':False},0.
    def plan(value):
        seen.append((value['n'],candidate[0]))
        candidate[0]+=1
        if value['n']==1:
            started.set();assert newer.wait(2);sleep(.02)
        return dict(value,return_plan={'candidate':candidate[0]},rail_continue=False),0.
    out=run_iterative(captures(),config(),lambda c:({},0.),solve,7,realtime=True,plan=plan)
    assert seen==[(1,10),(2,11)]
    plans=[u for u in out['updates'] if u['result'].get('return_plan')]
    assert [u['result']['n'] for u in plans]==[2]
    assert out['metrics']['superseded_solutions']==1
    assert plans[0]['result']['return_plan']['candidate']==12


def test_return_can_use_latest_accepted_flight_while_new_observations_are_being_fitted():
    planning, refitting, candidate=Event(),Event(),Event()
    def solve(rows):
        if len(rows)==2:
            assert planning.wait(2);refitting.set()
            assert candidate.wait(2);sleep(.02)
        return {'n':len(rows),'rail_continue':False},0.
    def plan(value):
        if value['n']==1:
            planning.set();assert refitting.wait(2);candidate.set()
        return dict(value,return_plan={'candidate':value['n']},rail_continue=False),0.
    out=run_iterative(captures(),config(),lambda c:({},0.),solve,7,realtime=True,plan=plan)
    plans=[u for u in out['updates'] if u['result'].get('return_plan')]
    assert [u['result']['n'] for u in plans]==[1,2]
    # The first result is still current for the return rail: no newer flight
    # estimate has reached it yet. New raw frames alone do not cancel its work.
    assert plans[0]['available_s'] < out['estimates'][-1]['available_s']


def test_converged_worker_waits_for_new_input_without_unchanged_restart():
    seen=[]
    out=run_iterative(captures(),config(),lambda c:({},0.),
        lambda rows:(seen.append(len(rows)) or {'rail_continue':False},0.),7,
        realtime=True,plan=lambda value:(dict(value,return_plan=None,rail_continue=False),0.))
    assert seen==[1,2]
    assert out['metrics']['queue_dropped']==0


def test_workers_bound_unchanged_input_iterations_and_drain_every_frame():
    out=run_iterative(captures()[:1],config(),lambda c:({},0.),
        lambda rows:({'rail_continue':True,'rail_publish':False},0.),7,
        realtime=True,plan=lambda value:(value,0.))
    assert len([j for j in out['jobs'] if 'estimation_start_s' in j])==16
    assert out['metrics']['rail_budget_stops']==1
    assert not out['estimates']
    assert len(out['observations'])==1


def test_detection_charged_extra_preserves_fifo_and_causal_handoff():
    out=run_iterative(captures(),config(detection_extra_ms=10.),lambda c:({},0.),
        lambda rows:None,7,realtime=True,plan=lambda value:(value,0.))
    jobs=[j for j in out['jobs'] if 'detection_start_s' in j]
    assert jobs[1]['detection_start_s'] >= jobs[0]['detection_end_s']
    assert all(o['available_s']>=j['detection_end_s'] for o,j in zip(out['observations'],jobs))


def test_same_observation_valid_refinement_can_clear_bootstrap_hold():
    calls=[0]
    def solve(rows):
        calls[0]+=1
        return {'blocks_previous_plan':calls[0]==1,'rail_continue':calls[0]==1},0.
    out=run_iterative(captures()[:1],config(),lambda c:({},0.),solve,7,realtime=True,
        plan=lambda value:(dict(value,return_plan=None if value.get('blocks_previous_plan') else {'ok':True},rail_continue=False),0.))
    assert len(out['estimates'])==2
    assert any(u['result'].get('return_plan') for u in out['updates'])
    assert len({e['observation_version'] for e in out['estimates']})==1


def test_new_flight_revokes_old_command_permission_without_resetting_candidate_input():
    from ping_pong_sim.timing_return import eligible_return_updates
    planning, refitting, emitted=Event(),Event(),Event()
    inputs=[]
    def solve(rows):
        if len(rows)==2:
            assert planning.wait(2);refitting.set();assert emitted.wait(2);sleep(.02)
        return {'n':len(rows),'rail_continue':False},0.
    def plan(value):
        inputs.append(value)
        if value['n']==1:
            planning.set();assert refitting.wait(2);emitted.set()
        return dict(value,return_plan={'ok':True} if value['n']==1 else None,rail_continue=False),0.
    out=run_iterative(captures(),config(),lambda c:({},0.),solve,7,realtime=True,plan=plan)
    assert any(u['result'].get('return_plan') for u in out['updates'])
    assert all(not x.get('blocks_previous_plan') for x in inputs)
    for u in out['updates']:
        u['aware_point']=[0,0,0]
    assert eligible_return_updates(out['updates'],.41)==[]


@pytest.mark.parametrize('duration',[float('nan'),-.1])
def test_invalid_detector_charge_rejected(duration):
    with pytest.raises(ValueError,match='detector duration'):
        run_iterative(captures()[:1],config(),lambda c:({},duration),lambda rows:None,7,
            realtime=True,plan=lambda value:(value,0.))


def test_pipeline_mode_routes_to_dedicated_iterative_workers():
    from ping_pong_sim.virtual_time import run_pipeline
    out=run_pipeline(captures()[:1],config(iterative_rails=True),lambda c:({},0.),
        lambda rows:({'rail_continue':False},0.),seed=7,realtime=True,
        plan=lambda value:(dict(value,return_plan={'ok':True},rail_continue=False),0.))
    assert out['metrics']['iterative_worker_submissions']==2
    assert out['metrics']['iterative_steps']==2
    assert out['execution']['iterative_rails']['enabled']


def test_charged_numerical_steps_never_overlap_on_same_rail():
    count=[0]
    def solve(rows):
        count[0]+=1
        return {'rail_continue':count[0]<3},.015
    out=run_iterative(captures()[:1],config(solver_extra_ms=5),lambda c:({},0.),solve,7,
        realtime=True,plan=lambda value:(dict(value,return_plan={'ok':True},rail_continue=False),.01))
    for lane in ('estimation','solver'):
        steps=sorted((j for j in out['jobs'] if lane+'_start_s' in j),key=lambda j:j[lane+'_start_s'])
        assert len(steps)>=2
        assert all(b[lane+'_start_s']>=a[lane+'_end_s'] for a,b in zip(steps,steps[1:]))


def test_worker_failure_propagates_and_shutdown_wakes_waiting_peer():
    def fail(rows):
        raise RuntimeError('deliberate step failure')
    with pytest.raises(RuntimeError,match='deliberate step failure'):
        run_iterative(captures()[:1],config(),lambda c:({},0.),fail,7,
            realtime=True,plan=lambda value:(value,0.))
