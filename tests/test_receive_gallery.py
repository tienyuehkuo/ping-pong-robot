"""Scenario validation only: world contact truth never enters the controller."""
import numpy as np
import pytest
from ping_pong_sim.demos.rgb_table_scene import launch, flight_info, simulate
from ping_pong_sim.timing_return import execute_return
from ping_pong_sim.virtual_time import TimingConfig, timing_query_values
from ping_pong_sim.bounce_receive import rebound_prediction, ReboundFlight
from ping_pong_sim.ball_physics import Aerodynamics


@pytest.mark.parametrize("case",range(16))
def test_all_receive_families_bounce_on_correct_half_in_native_world(case):
    side=1 if case%2==0 else -1
    cfg=TimingConfig(receive_after_bounce=True,receiving_side=side,hit_time_s=.85)
    for seed in (0,20261207):
        r=execute_return(seed,case,[],cfg,follow=0.)
        hits=r["incoming_table_contacts"]
        assert hits,(seed,case,r["environment_contacts"])
        first=hits[0]
        assert .35<first["time_s"]<.65
        assert .02<side*first["position"][0]<1.37
        assert abs(first["position"][1])<.7625
        assert not [e for e in r["environment_contacts"] if e["object"]=="net" and e["time_s"]<first["time_s"]]
        assert r["contact_count"]==0 and r["committed_update"] is None
        np.testing.assert_array_equal(r["positions"][0],launch(seed,case,receive=True)[0])


def test_receive_gallery_is_deterministic_and_metadata_identifies_it():
    for case in range(16):
        a=launch(42,case,receive=True);b=launch(42,case,receive=True)
        for x,y in zip(a,b):np.testing.assert_array_equal(x,y)
        info=flight_info(42,case,receive=True)
        assert info["launch_set"]=="table_receive" and len(info["families"])==8
        np.testing.assert_array_equal(info["position_m"],a[0])
    assert flight_info(42,0)["launch_set"]=="stress"


def test_original_gallery_remains_explicit_and_fixed_diagnostic_unchanged():
    cfg=TimingConfig(receive_after_bounce=True,hit_time_s=.85,launch_set="stress")
    r=execute_return(20261207,0,[],cfg,follow=0.)
    np.testing.assert_array_equal(r["positions"][0],launch(20261207,0)[0])
    legacy=execute_return(20261207,0,[],TimingConfig(),follow=0.)
    np.testing.assert_array_equal(legacy["positions"][0],launch(20261207,0)[0])
    assert TimingConfig(**timing_query_values({"launch_set":["stress"]})).launch_set=="stress"
    with pytest.raises(ValueError):TimingConfig(launch_set="hidden_filter")


def test_camera_capture_and_execution_share_receive_launch_and_physics():
    cfg=TimingConfig(receive_after_bounce=True,hit_time_s=.85)
    r=execute_return(20261207,0,[],cfg,follow=0.)
    ts=[0.,.5,.75]
    captured=simulate(20261207,0,ts,allow_contacts=True,receive=True)
    expected=np.column_stack([np.interp(ts,r["times"],np.asarray(r["positions"])[:,i]) for i in range(3)])
    np.testing.assert_allclose(captured,expected,atol=.0005,rtol=0.)


@pytest.mark.parametrize("seed",[0,42,20261207,20261218])
def test_receive_gallery_predicts_bounces_without_resampling(seed):
    for case in range(16):
        p,v,w=launch(seed,case,receive=True)
        side=1 if case%2==0 else -1
        fit=ReboundFlight(p,v,w,1.,Aerodynamics())
        _,meta=rebound_prediction(fit,{"segment":"pre","status":"predicted"},side,1.2)
        assert .35<meta["bounce_time_s"]<.65 and not meta["confirmed"]
