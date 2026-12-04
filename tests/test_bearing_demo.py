import os
import numpy as np
import pytest
from ping_pong_sim import bearing_demo


def test_independent_world_and_measurements(monkeypatch):
    original=bearing_demo.estimate; received=[]
    def spy(observations,**kwargs):
        assert observations.shape==(16,3)
        assert set(kwargs)=={'angular_sigma_rad'}
        received.append(observations.copy())
        return original(observations,**kwargs)
    monkeypatch.setattr(bearing_demo,'estimate',spy)
    model,data,truth,predicted,observer,report=bearing_demo.make_case()
    assert len(received)==1
    np.testing.assert_allclose(truth,predicted,atol=1e-8)
    assert report['observed_until_s']==.5
    assert report['future_200ms_error_m']<1e-8
    assert model.nbody==2 and model.ngeom==2
    assert data.ncon==0


def test_noise_changes_estimate_not_world():
    a=bearing_demo.make_case(0.)
    b=bearing_demo.make_case(.001)
    np.testing.assert_array_equal(a[2],b[2])
    assert np.linalg.norm(a[3]-b[3])>.001
    assert b[-1]['future_200ms_error_m']<1


@pytest.mark.skipif(os.getenv('TEST_NATIVE_RENDER')!='1',reason='native renderer opt-in')
def test_native_frames():
    frames=bearing_demo.render_case(bearing_demo.make_case(.001))
    assert set(frames)=={'overview','side'}
    for view in frames.values():
        assert len(view)==31
        assert len(set(view))==31
        assert view[0].startswith(b'\x89PNG')
