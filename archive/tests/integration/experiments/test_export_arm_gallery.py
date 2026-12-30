from io import BytesIO
import json
from urllib.parse import urlsplit, parse_qs
import pytest
from PIL import Image
from ping_pong_sim.experiments.arms import export_arm_gallery as module


def test_export_tiles_existing_pngs_without_generate_calls(monkeypatch, tmp_path):
    calls = []
    batch = dict(
        provenance=dict(experiment='arms'),
        fps=12,
        times_s=[0, 0.0833],
        designs=[dict(name='Arm ' + str(i)) for i in range(10)],
    )

    def request(url, **kwargs):
        calls.append(url)
        if '/api/runs/' in url:
            return BytesIO(json.dumps(batch).encode())
        assert '/lab/arms/frame?' in url
        query = parse_qs(urlsplit(url).query)
        index = int(query['index'][0])
        design = int(query['camera'][0])
        image = Image.new('RGB', (480, 320), (design * 20, index * 120, 50))
        out = BytesIO()
        image.save(out, format='PNG')
        return BytesIO(out.getvalue())

    monkeypatch.setattr(module, 'urlopen', request)
    output = tmp_path / 'ten.gif'
    module.export('http://example.invalid', 'fixture', output, width=160)
    with Image.open(output) as image:
        assert image.n_frames == 2 and image.width == 800
        assert image.info['loop'] == 0
    assert len(calls) == 21 and not any('generate' in u for u in calls)


def test_export_rejects_invalid_size_before_network(tmp_path):
    with pytest.raises(ValueError):
        module.export('http://invalid', 'run', tmp_path / 'x.gif', width=1)
