"""Unified application routing/provenance; rendering is opt-in."""

import json
import os
from http.server import HTTPServer
from threading import Thread
from urllib.request import urlopen
from urllib.error import HTTPError
import pytest
from ping_pong_sim.demos.lab_app import Lab, configuration, handler, page, profile, EXPERIMENTS


def fake(config):
    return dict(events=[dict(time_s=0)], settings=config), {(2, 0, False): b'png-fixture'}


def test_shared_configuration_and_validation():
    c = configuration(
        dict(seed=['42'], case=['8'], mode=['noise'], delivery_ms=['45'], target_x=['-.6'])
    )
    assert c['seed'] == 42 and c['case'] == 8 and c['mode'] == 'noise'
    assert c['timing']['delivery_ms'] == 45 and c['target']['x'] == -0.6
    with pytest.raises(ValueError):
        configuration(dict(mode=['bogus']))
    with pytest.raises(ValueError):
        configuration(dict(delivery_ms=['nan']))


def test_receive_configuration_retained_but_not_applied_to_timing(monkeypatch):
    from ping_pong_sim.demos import timing_demo

    calls = []

    def batch(seed, case, mode, config, **kwargs):
        calls.append((config, kwargs))
        return {}, {}

    monkeypatch.setattr(timing_demo, 'make_batch', batch)
    cfg = configuration(dict(receive_after_bounce=['true']))
    result = Lab().generate('timing', cfg)
    used, options = calls[0]
    assert not used.receive_after_bounce and used.hit_time_s == 0.45
    assert not options['physical']
    assert result['provenance']['config']['timing']['receive_after_bounce']
    assert any('Receive-after-bounce' in d for d in result['provenance']['deviations'])


def test_receive_ui_is_default_and_shared_navigation_preserves_horizon():
    html = page('return').decode()
    assert 'id="receive_after_bounce"' in html and 'id="receiving_side"' in html
    assert 'window.receiveControls?.()' in html
    assert 'Number(shared.hit_ms||1200)/1000' in html
    assert 'batch.executions.aware.hit_time_s' in html
    assert html.index('Predict ahead / confirm rebound (default)') < html.index(
        'Fixed-hit diagnostic</option>'
    )
    assert 'value="1200" min="850" max="1400"' in html
    assert 'shared.receive_default_v2=true' in html
    assert 'if(window.labRestore){window.labRestore()}else{receiveControls()}generate();' in html
    assert '<!-- lab-shell -->' not in html


def test_physical_api_defaults_to_receive_but_explicit_fixed_mode_remains():
    from ping_pong_sim.demos.closed_loop_demo import generate_query

    cfg = configuration({}, physical=True)['timing']
    assert cfg['receive_after_bounce'] and cfg['hit_time_s'] == 1.2
    assert not configuration({})['timing']['receive_after_bounce']
    legacy = configuration(dict(receive_after_bounce=['false']), physical=True)['timing']
    assert not legacy['receive_after_bounce'] and legacy['hit_time_s'] == 0.45

    class Demo:
        def generate(self, *args):
            return args[3]

    assert generate_query(Demo(), {}).receive_after_bounce
    assert not generate_query(Demo(), dict(receive_after_bounce=['false'])).receive_after_bounce


def test_receive_gallery_menu_lists_all_families_and_keeps_next_direction():
    from ping_pong_sim.simulation.table_scene import RECEIVE_FAMILIES

    html = page('return').decode()
    for i, family in enumerate(RECEIVE_FAMILIES):
        assert f'<option value="{i}">{family[0]}</option>' in html
    assert "Number($('case').value)+2" in html
    assert 'value="receive_v1"' in html
    legacy = configuration(dict(launch_set=['receive_v1']), physical=True)
    assert legacy['timing']['launch_set'] == 'receive_v1'


def test_run_recording_isolated_assets_and_provenance():
    lab = Lab(dict(camera=fake, timing=fake))
    c = configuration({})
    a = lab.generate('camera', c)
    b = lab.generate('timing', c)
    assert a['revision'] != b['revision']
    assert a['provenance']['config_sha256'] == b['provenance']['config_sha256']
    assert a['provenance']['world_profile_sha256'] == b['provenance']['world_profile_sha256']
    assert a['provenance']['world_profile'] == profile()
    assert lab.runs[a['revision']]['assets'][(2, 0, False)] == b'png-fixture'
    json.dumps(a, allow_nan=False)


@pytest.mark.parametrize('experiment', EXPERIMENTS)
def test_pages_have_common_state_and_no_iframes(experiment):
    html = page(experiment).decode()
    assert 'labExperiment' in html and 'labRestore' in html and '<iframe' not in html
    assert 'labExport' in html and 'sessionStorage' in html
    if experiment == 'comparison':
        assert 'backprop-view' in html and 'viewTimes' in html


@pytest.mark.parametrize('experiment', EXPERIMENTS)
def test_retained_pages_display_deprecation_notice(experiment):
    html = page(experiment).decode()
    assert 'id="labDeprecation"' in html
    assert 'Deprecated demo (2026-12-22).' in html
    assert 'The default Compose launch opens a separate minimal random rally demo.' in html


def test_retained_launcher_reports_deprecation(monkeypatch, capsys):
    from ping_pong_sim.demos import lab_app

    class Server:
        server_port = 8080

        def __init__(self, address, request_handler):
            assert address == ('127.0.0.1', 8080)
            self.closed = False

        def serve_forever(self):
            pass

        def server_close(self):
            self.closed = True

    monkeypatch.setattr('sys.argv', ['ping-pong-lab'])
    monkeypatch.setattr(lab_app, 'HTTPServer', Server)
    lab_app.main()
    output = capsys.readouterr().out
    assert 'DEPRECATED (2026-12-22)' in output
    assert 'Ping-Pong Lab http://127.0.0.1:8080' in output


def test_simplified_return_keeps_research_and_diagnostics_separate():
    html = page('return').decode()
    assert 'id="advancedSettings"' in html
    assert 'id="targetSettings"' in html
    assert 'id="diagnostics"' in html
    assert (
        html.index('id="aware"')
        < html.index('id="processingSection"')
        < html.index('id="diagnostics"')
    )
    assert 'id="solverExperiments" hidden' in html
    assert 'Run return' in html and 'Physical target error:' in html
    assert 'href="/lab/research/"' in html
    assert "shared[id]='false'" in html


def test_retention_and_config_snapshot():
    lab = Lab(dict(camera=fake), max_runs=2)
    c = configuration({})
    a = lab.generate('camera', c)
    c['seed'] = 44
    assert a['provenance']['config']['seed'] != 44
    lab.generate('camera', c)
    lab.generate('camera', c)
    assert len(lab.runs) == 2 and a['revision'] not in lab.runs


def test_http_run_export_and_old_frames_survive_new_run():
    lab = Lab(dict(camera=fake))
    server = HTTPServer(('127.0.0.1', 0), handler(lab))
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    base = 'http://127.0.0.1:' + str(server.server_port)

    def get(path):
        return urlopen(base + path)

    try:
        assert get('/health').read() == b'ok'
        research = get('/lab/research/').read().decode()
        assert 'Research tools' in research and '/lab/return/?research=1' in research
        assert 'No physical racket return' in research
        a = json.load(get('/lab/camera/generate?seed=42'))
        json.load(get('/lab/camera/generate?seed=43'))
        assert json.load(get('/api/runs/' + a['revision'])) == a
        assert (
            get('/lab/camera/frame?camera=2&index=0&revision=' + a['revision']).read()
            == b'png-fixture'
        )
        assert len(json.load(get('/api/runs'))) == 2
        with pytest.raises(HTTPError) as e:
            get('/lab/camera/generate?mode=invalid')
        assert e.value.code == 400
        with pytest.raises(HTTPError) as e:
            get('/lab/timing/batch?run=' + a['revision'])
        assert e.value.code == 400
    finally:
        server.shutdown()
        server.server_close()
        worker.join()


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='opt-in native rendering')
def test_table_native_run_records_measured_bounce():
    lab = Lab()
    batch = lab.generate('table', configuration({}))
    assert batch['contact_time_s'] is not None
    assert batch['outgoing']['velocity'][2] > 0
    assert batch['measured_restitution'] > 0
    assets = lab.runs[batch['revision']]['assets']
    assert len(assets) > 50 and len(set(assets.values())) > 20
