"""Attach concept-05 arm IK to a preserved native rally; no controller rerun.

python -m ping_pong_sim.experiments.arms.replay_rally_arms recording.json --output reports/rally-arm --port 18808
"""

import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
from http.server import HTTPServer
from PIL import Image, GifImagePlugin
from ping_pong_sim.simulation.rally_arm import attach_arms
from ping_pong_sim.simulation.rally_world import rally_xml
from ping_pong_sim.demos.rally_demo import render_playback
from ping_pong_sim.demos.lab_app import Lab, handler, configuration


def replay(source):
    batch = deepcopy(source)
    batch['arm_kinematics'] = attach_arms(batch['samples'])
    batch['arm_replay'] = dict(
        source_run_id=source.get('revision'),
        scope='Offline arm attachment to preserved native ball/racket states; no new controller execution or physical rally claim.',
    )
    assets = render_playback(rally_xml(), batch['samples'], batch['legs'])
    return batch, assets


def export(batch, assets, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    (output / 'recorded.json').write_text(json.dumps(batch))
    frames = output / 'frames'
    frames.mkdir(exist_ok=True)
    images = []
    for i in range(len(batch['samples'])):
        path = frames / f'{i:04d}.png'
        path.write_bytes(assets[(2, i, False)])
        with Image.open(path) as im:
            images.append(
                im.convert('RGB')
                .resize((480, 300), Image.Resampling.LANCZOS)
                .convert('P', palette=Image.Palette.ADAPTIVE, colors=256)
            )
    times = [s['time_s'] for s in batch['samples']]
    durations = [
        max(10, round(b * 100) * 10 - round(a * 100) * 10) for a, b in zip(times, times[1:])
    ] + [20]
    # Explicit full frames preserve identical native frames and recorded timing.
    with (output / 'rally-arms.gif').open('wb') as fp:
        for block in GifImagePlugin._get_global_header(images[0], dict(loop=0)):
            fp.write(block)
        for im, duration in zip(images, durations):
            GifImagePlugin._write_frame_data(
                fp, im, (0, 0), dict(duration=duration, disposal=2, include_color_table=True)
            )
        fp.write(b';')
    with Image.open(output / 'rally-arms.gif') as gif:
        if gif.n_frames != len(images):
            raise ValueError('GIF lost native frames')
    sheet = Image.new('RGB', (480 * 3, 300 * 3))
    for n, i in enumerate([0, 20, 42, 48, 51, 65, 80, 88, len(images) - 1]):
        sheet.paste(images[min(i, len(images) - 1)].convert('RGB'), ((n % 3) * 480, (n // 3) * 300))
    sheet.save(output / 'contact-sheet.jpg')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=0)
    args = parser.parse_args()
    raw = args.recording.read_bytes()
    source = json.loads(raw)
    batch, assets = replay(source)
    batch['arm_replay']['source_sha256'] = hashlib.sha256(raw).hexdigest()
    config = source.get('provenance', {}).get('config') or configuration({})
    lab = Lab(dict(rally=lambda _: (deepcopy(batch), assets)))
    recorded = lab.generate('rally', config)
    export(recorded, assets, args.output)
    print(
        json.dumps(
            dict(
                revision=recorded['revision'],
                frames=len(recorded['samples']),
                arm_kinematics=recorded['arm_kinematics'],
            )
        ),
        flush=True,
    )
    if args.port:
        server = HTTPServer((args.host, args.port), handler(lab))
        print(
            f'Preserved-rally arm replay http://{args.host}:{server.server_port}/lab/rally/',
            flush=True,
        )
        try:
            server.serve_forever()
        finally:
            server.server_close()


if __name__ == '__main__':
    main()
