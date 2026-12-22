"""Export the existing full incoming-ball interaction as a native-rendered GIF."""

import argparse
import json
from importlib.resources import files
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from ping_pong_sim.demos.interception_demo import make_case, Renderer
from ping_pong_sim.physics.calibrated_contact import CalibratedContactLaw
from ping_pong_sim.experiments.flight.convergence_backprop import font


def render(output, seed=7):
    output = Path(output)
    if output.exists():
        raise FileExistsError('Use a fresh output folder')
    output.mkdir(parents=True)
    frozen = json.loads(
        files('ping_pong_sim').joinpath('data/models/calibrated-contact.json').read_text()
    )
    case = make_case(
        seed,
        gradient_mode='backprop',
        flight_dt=0.064,
        minimum_follow=0.8,
        contact_law=CalibratedContactLaw(**frozen['law']),
    )
    report = case['report']
    (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    renderer = Renderer()
    frames = []
    try:
        times = np.linspace(case['interaction']['times'][0], case['interaction']['times'][-1], 121)
        for i, t in enumerate(times):
            frame = Image.fromarray(renderer.frame(case, float(t)))
            d = ImageDraw.Draw(frame)
            d.rectangle((0, 0, 900, 83), fill='#101925')
            d.text(
                (15, 6),
                '64 ms flight search | 1 ms verification | SLSQP backprop',
                font=font(22),
                fill='white',
            )
            d.text(
                (15, 36),
                f'Flight: {report["flight"]["status"]} | MuJoCo contacts: {report["simulation"]["contact_count"]} | 0.2x replay',
                font=font(19),
                fill='#79cfff',
            )
            d.text(
                (15, 61),
                'Orange: simulated rebound | magenta: flight plan | yellow cross: requested target',
                font=font(16),
                fill='white',
            )
            frames.append(frame)
            if i in (0, 35, 75):
                frame.save(output / f'frame-{i}.png')
    finally:
        renderer.close()
    assert not np.array_equal(np.asarray(frames[0]), np.asarray(frames[-1]))
    frames[0].save(
        output / 'demo-64ms.gif', save_all=True, append_images=frames[1:], duration=40, loop=0
    )
    print(
        json.dumps(dict(flight=report['flight'], simulation=report['simulation']), indent=2),
        flush=True,
    )
    return report


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--output', required=True)
    p.add_argument('--seed', type=int, default=7)
    a = p.parse_args()
    render(a.output, a.seed)
