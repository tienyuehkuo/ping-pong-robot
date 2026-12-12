"""Handoffs mean downstream availability, not dispatch or capture time."""
from ping_pong_sim.virtual_time import TimingConfig, run_pipeline


def test_handoffs_use_charged_detection_and_accepted_estimate_availability():
    out = run_pipeline([dict(id='a', camera=0, capture_s=0.)],
        TimingConfig(delivery_ms=10., jitter_ms=0., detection_extra_ms=7.),
        lambda c: ({'ok': True}, .003), lambda rows: ({'fit': True}, .005),
        plan=lambda fit: ({'return_plan': None}, .002))
    observation, estimate = out['handoffs']
    assert observation == dict(source='image', destination='incoming_estimation',
        available_s=.02, id='a', kind='observation', provisional=False)
    accepted = out['estimates'][0]
    assert estimate['available_s'] == accepted['available_s']
    assert estimate['available_s'] > observation['available_s']
    assert estimate['id'] == accepted['id']
    assert estimate['kind'] == 'estimate'


def test_hold_is_a_distinct_control_handoff_not_an_estimate():
    out = run_pipeline([dict(id='a', camera=0, capture_s=0.)],
        TimingConfig(delivery_ms=0., jitter_ms=0.),
        lambda c: ({}, .001), lambda rows: ({'blocks_previous_plan': True}, .002),
        plan=lambda fit: (_ for _ in ()).throw(AssertionError('hold must not plan')))
    assert out['handoffs'][-1]['kind'] == 'safety_hold'
    assert out['handoffs'][-1]['available_s'] == out['estimates'][0]['available_s']
