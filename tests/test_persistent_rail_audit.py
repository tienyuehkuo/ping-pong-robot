from ping_pong_sim.experiments.persistent_rail_audit import publication_summary


def test_only_callback_children_count_as_progressive_publications():
    batch = dict(jobs=[dict(id='estimate:1'),
        dict(id='estimate:1:update:1', parent_job_id='estimate:1'),
        dict(id='estimate:1:update:2', parent_job_id='estimate:1'),
        dict(id='plan:1'), dict(id='estimate:2')],
        detections=[dict(id='a'), dict(id='b')],
        scheduler_execution=dict(persistent_rails=dict(enabled=True)))
    result = publication_summary(batch)
    assert result['progressive_publications_by_worker_job'] == {'estimate:1': 2}
    assert result['max_publications_in_one_job'] == 2
    assert result['retained_observations'] == 2
    assert result['execution'] == batch['scheduler_execution']
