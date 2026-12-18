"""Spatial receive selection and causal acquisition, independent of world truth."""
import json
from pathlib import Path
import numpy as np
import pytest
from ping_pong_sim.bounce_receive import ReboundFlight, choose_interception
from ping_pong_sim.ball_physics import Aerodynamics
from ping_pong_sim.virtual_time import TimingConfig, run_pipeline


def config(**kwargs):
    return TimingConfig(receive_after_bounce=True,hit_time_s=1.2,**kwargs)


def test_edge_arrival_depends_on_speed_and_can_precede_capture_horizon():
    selected=[]
    for speed in (2.,4.):
        fit=ReboundFlight(np.array([.5,0,.02]),np.array([speed,0,3.]),np.zeros(3),1.3,Aerodynamics())
        meta=dict(bounce_time_s=.3,receiving_side=1,valid_until_s=1.1)
        t=choose_interception(fit,meta,config(),.1)
        assert meta['interception']['preferred_region']
        assert abs(fit.predict([1+t])[0,0]-1.37)<.02
        assert t<.8
        selected.append(t)
    assert selected[1]<selected[0]-.15


@pytest.mark.parametrize('scheduler',['concurrent','serial'])
def test_acquisition_stops_at_commit_but_drains_earlier_frames(scheduler):
    cfg=config(scheduler=scheduler,delivery_ms=100,jitter_ms=0,command_ms=0,reaction_ms=0)
    times=np.linspace(.3,1.2,91)
    points=np.column_stack((1.37+(times-.6),np.zeros(len(times)),.3-(times-.6)))
    def detect(c):return dict(row=None),.001
    def solve(obs):
        return dict(curve_times_s=times.tolist(),curve_world=points.tolist(),
            receive=dict(receiving_side=1,bounce_time_s=.3,valid_until_s=1.1),blocks_previous_plan=False),.001
    def plan(value):
        value['return_plan']=dict(deadline_s=.6,contact_position=[1.37,0,.3],estimated_incoming_velocity=[1,0,-1])
        return value,.001
    captures=[dict(id=str(i),camera=0,capture_s=t) for i,t in enumerate((.1,.5,.55,.56,.6,.7))]
    out=run_pipeline(captures,cfg,detect,solve,plan=plan)
    audit=out['execution']['receive_acquisition'];commit=audit['commitment']
    assert commit['capture_end_s']==pytest.approx(.56)
    assert {d['id'] for d in out['deliveries']}=={'0','1','2'}
    assert {o['id'] for o in out['observations']}=={'0','1','2'}
    assert any(o['capture_s']<.56<o['available_s'] for o in out['observations'])
    assert out['metrics']['captures_not_acquired']==3
    assert out['metrics']['queue_dropped']==out['metrics']['stale_dropped']==0
    assert all(j['capture_s']<.56 for j in out['jobs'])


def test_recorded_fast_case_can_commit_near_edge_before_800ms():
    from ping_pong_sim.experiments.receive_recording_audit import replay,summary
    d=json.loads((Path(__file__).parent/'fixtures/receive_case50_bearings.json').read_text())
    pipeline,r=replay(d,modeled_costs=True)
    out=summary(pipeline,r)
    assert r['committed_update'] is not None
    assert .45<r['hit_time_s']<.8
    commitment=pipeline['execution']['receive_acquisition']['commitment']
    assert commitment['update_id']==r['committed_update']
    assert commitment['capture_end_s']==r['commit_cutoff_s']
    assert all(c['capture_s']<r['commit_cutoff_s'] for c in pipeline['deliveries'])
    assert pipeline['metrics']['captures_not_acquired']>0
    plan=next(u['result']['return_plan'] for u in pipeline['updates'] if u['id']==r['committed_update'])
    assert 1.12<=plan['contact_position'][0]<=1.72
    assert r['contact_count']==1 and r['legal_receive']
    assert out['activation_overlap_m']==0 and out['max_racket_penetration_m']<.001
    assert out['outgoing']['velocity'][0]<0
    # Target quality is scored independently; legal contact is not 5cm acceptance.
    assert isinstance(out['physical_target_met'],bool)


def test_contradiction_does_not_close_acquisition_without_valid_commit():
    from ping_pong_sim.bounce_receive import ReceiveAcquisition
    times=np.linspace(.3,1.2,91)
    points=np.column_stack((1.37+(times-.6),np.zeros(len(times)),.3-(times-.6)))
    result=dict(curve_times_s=times.tolist(),curve_world=points.tolist(),
        receive=dict(receiving_side=1,bounce_time_s=.3,valid_until_s=1.1),
        return_plan=dict(deadline_s=.6,contact_position=[1.37,0,.3],estimated_incoming_velocity=[1,0,-1]))
    update=dict(id='prepared',effective_s=.4,result=result)
    conflicting=dict(result,curve_world=(points+[.2,0,0]).tolist())
    acquisition=ReceiveAcquisition(config(),[update],[dict(available_s=.5,result=conflicting)])
    acquisition.prepare(update)
    assert acquisition.check(.56) is None
    assert acquisition.accepts(.7)
