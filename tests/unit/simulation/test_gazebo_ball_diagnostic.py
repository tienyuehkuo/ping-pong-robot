from ping_pong_sim.simulation.gazebo_ball_diagnostic import BallBounceDiagnostic


def sample(t, z, vz, trial='t'):
    return dict(
        trial=trial,
        time_s=t,
        ball_position=[-0.6, 0, z],
        ball_velocity=[0, 0, vz],
        ball_spin=[0, 0, 0],
        plugin_status={'trial': trial, 'launched': True},
        physics={},
    )


def complete(d, contact=True):
    g = 0.78
    # A 0.3m release at rest yields impact speed ~2.425; bounce profile synthetic.
    v = (2 * 9.81 * 0.3) ** 0.5
    e = d.expected_restitution
    d.observe_telemetry(sample(0, g + 0.3, -v * 0.7))
    d.observe_telemetry(sample(0.1, g + 0.005, -v))
    d.observe_telemetry(sample(0.101, g + 0.005, v * e))
    if contact:
        d.observe_contacts(
            [
                dict(
                    time_s=0.101,
                    collisions=['ball::collision', 'table::top'],
                    positions=[[0, 0, 0.76]],
                )
            ]
        )
    d.observe_telemetry(sample(0.15, g + 0.05, 1.0))
    d.observe_telemetry(sample(0.25, g + 0.12, 0.0))


def test_separate_velocity_contact_peak_and_penetration_gates():
    d = BallBounceDiagnostic('t')
    complete(d)
    out = d.status()
    assert out['phase'] == 'finished'
    assert (
        out['checks']['native_ball_table_contact']
        and out['checks']['first_bounce_velocity_reversal']
    )
    assert out['checks']['restitution_within_tolerance'] and out['checks']['penetration_bounded']
    assert out['sample_count'] == 5 and 'samples' not in out


def test_velocity_sign_reversal_without_contact_cannot_pass():
    d = BallBounceDiagnostic('t')
    complete(d, contact=False)
    assert not d.status()['passed']


def test_unacknowledged_launch_and_mismatched_trials_do_not_pass():
    d = BallBounceDiagnostic('t')
    d.observe_telemetry(sample(0, 1.1, -1, 'other'))
    assert d.status()['phase'] == 'waiting'
    s = sample(0, 1.1, -1)
    s['plugin_status'] = {}
    d.observe_telemetry(s)
    assert d.status()['phase'] == 'failed' and not d.status()['passed']


def test_duplicate_reordered_and_late_contacts_cannot_change_completed_bounce():
    d = BallBounceDiagnostic('t')
    complete(d)
    before = d.status()
    d.observe_telemetry(sample(0.2, 0.9, 3))
    d.observe_contacts([dict(time_s=4.0, collisions=['ball', 'table'], positions=[])])
    assert d.status() == before


def test_native_string_ack_and_elapsed_time_support_success_at_large_world_time():
    d = BallBounceDiagnostic('t')
    v = (2 * 9.81 * 0.3) ** 0.5
    peak = 0.3 * d.expected_restitution**2
    for t, z, vz in [
        (100, 1.08, 0),
        (100.24, 0.785, -v),
        (100.241, 0.785, v * d.expected_restitution),
        (100.4, 0.78 + peak - 0.001, 0.05),
        (100.41, 0.78 + peak, -0.01),
    ]:
        s = sample(t, z, vz)
        s['plugin_status'] = 'launched'
        d.observe_telemetry(s)
    assert not d.status()['passed']
    # Delivery after the apex can still corroborate the first impact timestamp.
    d.observe_contacts([dict(time_s=100.24, collisions=['ball', 'table'], positions=[])])
    assert d.status()['passed']
    assert d.status()['phase'] == 'finished'


def test_old_contact_cannot_substitute_for_first_bounce_evidence():
    d = BallBounceDiagnostic('t')
    d.observe_contacts([dict(time_s=-1, collisions=['ball', 'table'], positions=[])])
    complete(d, contact=False)
    assert not d.status()['contact_evidence']
    assert not d.status()['passed']
