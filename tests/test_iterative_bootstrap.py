"""One numerical estimator invocation per public latest-input step."""
import json
from pathlib import Path
import numpy as np
import pytest
import ping_pong_sim.table_hit_detection as th
from ping_pong_sim.multiview_bearing import Observer


def recording():
    data=json.loads((Path(__file__).parent/'fixtures/bootstrap-case22.json').read_text())
    observers=[Observer(**o) for o in data['observers']]
    streams=[np.asarray([d['row'] for d in data['detections'] if d['camera']==c]) for c in range(2)]
    return streams,observers


def test_successful_bootstrap_defers_same_update_full_history_refit(monkeypatch):
    streams,observers=recording()
    detector=th.TableHitDetector(rail_loops=True,iterative_bootstrap=True)
    owner=object();calls=[]
    def fit(rows,observers,previous=None):
        calls.append(len(rows))
        return owner
    monkeypatch.setattr(detector,'_fit',fit)
    monkeypatch.setattr(detector,'_predict_hit',lambda fit:None)
    monkeypatch.setattr(detector,'_agrees',lambda *args:True)
    with pytest.raises(th.FlightStepPending):
        detector.update(streams,observers)
    assert len(calls)==1 and detector.prefit is owner
    detector.update(streams,observers)
    assert len(calls)==2 and calls[-1]==sum(map(len,streams))


@pytest.mark.parametrize('previous',[None,object()])
def test_failed_iterative_fit_never_cold_retries(monkeypatch,previous):
    streams,observers=recording()
    detector=th.TableHitDetector(rail_loops=True,iterative_bootstrap=True)
    calls=[]
    def fail(*args,**kwargs):
        calls.append(kwargs)
        assert kwargs['step_iterations']==1
        raise ValueError('failed current-input step')
    monkeypatch.setattr(th,'estimate',fail)
    rows=[(c,r) for c,s in enumerate(streams) for r in s]
    with pytest.raises(ValueError,match='failed current-input step'):
        detector._fit(rows,observers,previous)
    assert len(calls)==1


def test_untrusted_converged_fit_retains_numerical_seed_not_execution_permission(monkeypatch):
    from types import SimpleNamespace
    from ping_pong_sim.ball_physics import Aerodynamics
    streams,observers=recording()
    detector=th.TableHitDetector(rail_loops=True,iterative_bootstrap=True)
    fit=SimpleNamespace(epoch=1.,aerodynamics=Aerodynamics(),position=np.array([0.,0.,1.]),
        velocity=np.array([1.,0.,0.]),spin=np.zeros(3),status='not_converged',
        angular_rms_rad=.1,evaluations={'optimizer_converged':True})
    monkeypatch.setattr(th,'estimate',lambda *args,**kwargs:fit)
    with pytest.raises(ValueError,match='Untrusted'):
        detector._fit([(c,r) for c,s in enumerate(streams) for r in s],observers)
    assert detector.prefit is None
    assert detector._checkpoint is not None
    np.testing.assert_array_equal(detector._checkpoint[1].state[:3],fit.position)
