"""Metric semantics and explicit paired-scenario regression checks."""
import importlib.util
from pathlib import Path
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('paired',Path(__file__).resolve().parents[1]/'run_paired_batch.py')
paired=importlib.util.module_from_spec(spec)
# Root-level domain experiment modules are not installed packages.
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
spec.loader.exec_module(paired)

def clip(events=(),hit=True):
    return dict(contact_time=0 if hit else None, environment_contacts=list(events),
                outgoing=object() if hit else None,times=np.array([-.05,1.5]))

def table(t=.4,x=-.5):
    return dict(object='table',time=t,position=[x,0,.78])

def test_clean_landing_and_net_ordering():
    goal=paired.scenario(0)[0][1]
    result=paired.metrics(clip([table()]),goal)
    assert result['clean_return'] and result['hit']
    assert not paired.metrics(clip([dict(object='net',time=.2),table()]),goal)['clean_return']
    assert paired.metrics(clip([table(),dict(object='net',time=.8)]),goal)['clean_return']
    assert not paired.metrics(clip([table(x=.5)]),goal)['clean_return']
    assert not paired.metrics(clip([table(t=-.01),table()]),goal)['clean_return']
    assert not paired.metrics(clip(),goal)['clean_return']
    assert not paired.metrics(clip([table()],hit=False),goal)['clean_return']

def test_exception_retained_in_denominator():
    result=paired.summarize([dict(trial=0,error='failed')])
    assert result['n']==result['exceptions']==1
    assert result['solvers']['direct']['hit']==dict(count=0,denominator=1)
    assert result['paired']['n']==0

def test_explicit_comparison_preserves_original_target():
    sc,meta=paired.scenario(0)
    case=paired.make_comparison(seed=meta['seed']%2147483647,mode='arbitrary',scenario=sc,
        lead=.05,follow=1.5,time_bounds=(.05,1.),budget=20)
    shared=case['report']['shared']
    for key in ('position','velocity','spin'):
        np.testing.assert_array_equal(shared['requested'][key],getattr(sc[1],key))
    for name,c in case['cases'].items():
        assert c['interaction']['times'][-1]>=1.5
        np.testing.assert_allclose(c['interaction']['positions'][0],sc[0].position)
    assert shared['time_bounds']==[.05,1.]

def test_short_observation_rejected():
    with pytest.raises(ValueError,match='horizon'):
        paired.make_comparison(scenario=paired.scenario(0)[0],follow=.01)
