"""Latest-input candidate retention is separate from the historical slice baseline."""
import numpy as np
from types import SimpleNamespace
import ping_pong_sim.timing_return as tr


def test_new_revision_restores_budget_without_discarding_unvalidated_candidate(monkeypatch):
    seeds=[]
    surface=SimpleNamespace(normal=np.array([0.,0.,1.]),point_velocity=np.array([1.,2.,3.]))
    def step(*args,warm_start=None,on_search_iterate=None,**kwargs):
        seeds.append(warm_start)
        on_search_iterate(surface)
        return None
    monkeypatch.setattr(tr,'plan_return',step)
    session=tr.ReturnStepSession()
    for _ in range(16):
        candidate,again=session.step(object(),.45,object(),segment='pre',source=1)
    assert candidate is None and not again
    candidate,again=session.step(object(),.45,object(),segment='pre',source=2)
    assert candidate is None and again and session.steps==1
    assert seeds[-1]['surface_velocity']==[1.,2.,3.]
    session.step(object(),.45,object(),segment='post',source=3)
    assert seeds[-1] is None


def test_legacy_slice_session_does_not_adopt_unaccepted_iterate_hook(monkeypatch):
    hooks=[]
    def step(*args,**kwargs):
        hooks.append(kwargs.get('on_search_iterate'))
        return None
    monkeypatch.setattr(tr,'plan_return',step)
    session=tr.LegacyReturnStepSession()
    session.step(object(),.45,object(),segment='pre',source=1)
    assert hooks==[None]
