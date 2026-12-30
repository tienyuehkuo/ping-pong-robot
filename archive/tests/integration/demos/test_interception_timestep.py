import json
import inspect
from ping_pong_sim.planning.inverse_shot import SearchConfig
import pytest
from ping_pong_sim.demos import interception_demo as demo


def test_adopted_search_default():
    assert SearchConfig().dt == 0.064
    assert SearchConfig().verify_dt == 0.001
    assert inspect.signature(demo.make_case).parameters['flight_dt'].default == 0.064


@pytest.mark.parametrize('dt', [0.0, 0.001, -0.064, float('nan'), float('inf')])
def test_invalid_search_timestep(dt):
    with pytest.raises(ValueError, match='flight_dt'):
        demo.make_case(flight_dt=dt)


def test_64ms_reaches_search_and_preserves_fine_verification(monkeypatch):
    original = demo.search_shot
    configs = []

    def observe(*args, **kwargs):
        configs.append(kwargs['config'])
        return original(*args, **kwargs)

    monkeypatch.setattr(demo, 'search_shot', observe)
    case = demo.make_case(7, flight_dt=0.064, gradient_mode='backprop')
    assert configs[0].dt == 0.064 and configs[0].verify_dt == 0.001
    r = case['report']
    assert r['flight']['search_dt_s'] == 0.064 and r['flight']['verify_dt_s'] == 0.001
    assert r['flight']['status'] == 'target_met'
    assert r['simulation']['contact_count'] > 0
    assert not r['witness_disclosed_to_solver']
    json.dumps(r, allow_nan=False)
