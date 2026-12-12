from ping_pong_sim.experiments.rail_loop_audit import summarize


def update(uid, effective, *, hold=False, planned=True):
    return dict(id=uid, available_s=effective-.015, effective_s=effective,
                latest_capture_s=.1, estimate_id='flight:'+uid, aware_point=[0, 0, 0],
                result=dict(blocks_previous_plan=hold,
                            return_plan=dict(predicted_target_error_m=.02) if planned else None))


def batch(updates, committed=None):
    return dict(updates=updates, jobs=[], estimates=[],
                summary=dict(scheduler={}, solve_errors=[], aware=dict(
                    commit_cutoff_s=.41, committed_update=committed,
                    contact_count=0, actual_target_error_m=3., physical_target_met=False)))


def test_hold_can_remove_early_solution_from_commit_eligibility():
    result = summarize(batch([update('early', .2), update('hold', .3, hold=True, planned=False),
                              update('late', .42)]))
    assert result['solutions_effective_before_commit'] == 1
    assert result['solutions_eligible_at_commit'] == 0
    assert result['first_solution_available_s'] == .185
    assert result['committed_id'] is None
    assert result['committed_predicted_target_error_m'] is None


def test_commit_quality_is_not_best_cost_from_obsolete_input():
    updates = [update('old', .2), update('new', .4)]
    updates[0]['result']['return_plan']['predicted_target_error_m'] = .001
    result = summarize(batch(updates, 'new'))
    assert result['solutions_eligible_at_commit'] == 2
    assert result['committed_predicted_target_error_m'] == .02
    assert result['committed_estimate_id'] == 'flight:new'
    assert result['physical_target_error_m'] == 3.
    assert not result['physical_target_met']
    assert abs(result['committed_capture_age_s']-.31) < 1e-12
