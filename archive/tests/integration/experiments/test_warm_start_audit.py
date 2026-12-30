import json
from pathlib import Path
import numpy as np
from ping_pong_sim.experiments.control.warm_start_audit import replay


def test_recorded_warm_cold_replays_keep_history_and_predictions():
    fixture = json.loads((Path(__file__).parents[2] / 'fixtures/bootstrap-case22.json').read_text())
    cold = replay(fixture, False)
    warm = replay(fixture, True)
    assert cold['final_retained'] == warm['final_retained'] == 17
    assert warm['fits'][0]['initialization'] == 'linear_seed'
    assert all(f['initialization'] == 'previous_estimate' for f in warm['fits'][1:])
    assert all(f['initialization'] == 'linear_seed' for f in cold['fits'])
    for a, b in zip(cold['predictions'], warm['predictions']):
        assert (a is None) == (b is None)
        if a is not None:
            np.testing.assert_allclose(a, b, atol=1e-6, rtol=0)
