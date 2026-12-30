"""Exercise every RGB table flight family without filtering hard outcomes."""

import argparse
import io
import json
from pathlib import Path
from PIL import Image, ImageDraw
from ping_pong_sim.demos.rgb_demo import make_batch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=20261207)
    parser.add_argument('--output', default='reports/rgb-flight-gallery')
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    rows = []
    collage = Image.new('RGB', (1600, 4 * 330), '#101722')
    for index in range(16):
        batch, images = make_batch(args.seed, index, 'clean')
        last = batch['events'][-1]
        row = dict(
            case=index,
            flight=batch['flight'],
            direction=batch['scene']['direction'],
            frames=len(batch['events']),
            retained=last['retained'],
            status=last['solver_status'],
            forecast_error_m=last['forecast_error_m'],
            rejected=sum(e['detection']['status'] != 'detected' for e in batch['events']),
        )
        rows.append(row)
        if index % 2 == 0:
            frame = Image.open(io.BytesIO(images[(2, len(batch['events']) - 1, False)]))
            frame.thumbnail((400, 240))
            x, y = (index // 2 % 4) * 400, (index // 8) * 660
            collage.paste(frame, (x, y + 30))
            sensor = Image.open(io.BytesIO(images[(0, last['latest'][0], False)]))
            sensor.thumbnail((400, 300))
            collage.paste(sensor, (x, y + 330))
            draw = ImageDraw.Draw(collage)
            draw.text((x + 8, y + 8), batch['flight']['name'], fill='white')
            draw.text(
                (x + 8, y + 280), 'Camera 0 raw RGB; rejected ' + str(row['rejected']), fill='white'
            )
        (output / 'summary.json').write_text(json.dumps(dict(seed=args.seed, rows=rows), indent=2))
        print(json.dumps(row), flush=True)
    collage.save(output / 'gallery.png')


if __name__ == '__main__':
    main()
