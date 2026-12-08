import json
import os
import numpy as np
import pytest
from ping_pong_sim.timing_demo import make_batch


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1',reason='native rendering opt-in')
def test_camera_to_physical_contact_to_outgoing_rgb():
    batch,assets=make_batch(physical=True)
    aware=batch['summary']['aware']; ignored=batch['summary']['ignored']
    assert aware['contact_count'] == 1
    assert aware['actual_outgoing_diagnostic']['velocity'][0] < 0
    assert .40 < aware['contact_time_s'] < .49
    assert ignored['contact_count'] == 0
    assert min(aware['observed_detection_counts']) >= 4
    assert aware['camera_derived_outgoing_fit']['velocity'][0] < 0
    assert batch['duration_s'] > batch['timing']['hit_time_s']
    assert assets[(2,60,False)] != assets[(2,len(batch['events'])-1,False)]
    for policy in ('aware','ignored'):
        obs=batch['observations'][policy]
        worker_end=max(j.get('solver_end_s',j.get('detection_end_s',0.)) for j in batch['jobs'])
        assert all(d['detection_start_s'] >= max(d['arrival_s'],worker_end) for d in obs['detections'])
        for e in batch['events']:
            assert all(d is None or d['arrival_s']<=e['time_s'] for d in e['outgoing_delivered'][policy])
            assert all(d is None or d['available_s']<=e['time_s'] for d in e['outgoing_observed'][policy])
            if e['observer_fit'][policy] is not None:
                assert obs['fit_available_s'] <= e['time_s']
        assert obs['fit_start_s'] >= max(d['available_s'] for d in obs['detections'] if d['capture_s']<=.61)
    # No collision can precede the fixed capture window (.0..3), preserving RGB truth.
    a=batch['executions']['aware']; b=batch['executions']['ignored']
    early=np.array(a['times']) < .31
    np.testing.assert_array_equal(np.array(a['positions'])[early],np.array(b['positions'])[early])
    json.dumps(batch,allow_nan=False)


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1',reason='native rendering opt-in')
def test_blank_rgb_never_invents_return_or_outgoing_state():
    batch,_=make_batch(mode='blank',physical=True)
    for policy in ('aware','ignored'):
        assert batch['summary'][policy]['contact_count']==0
        assert batch['summary'][policy]['committed_update'] is None
        assert batch['summary'][policy]['camera_derived_outgoing_fit'] is None
        assert batch['summary'][policy]['observed_detection_counts']==[0,0]
    json.dumps(batch,allow_nan=False)
