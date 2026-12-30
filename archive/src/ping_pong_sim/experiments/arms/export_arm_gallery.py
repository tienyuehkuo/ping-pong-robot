"""Export an existing native arm-gallery recording as a labeled animated GIF.

No new poses, renders or simulation are generated; only recorded PNGs are tiled.
"""

import argparse
from io import BytesIO
import json
from pathlib import Path
from urllib.parse import urlencode, quote
from urllib.request import urlopen
from PIL import Image, ImageDraw, ImageFont


def export(base, run_id, output, width=320):
    if not 160 <= width <= 640:
        raise ValueError('tile width must be 160..640')
    base = base.rstrip('/')
    with urlopen(base + '/api/runs/' + quote(run_id, safe=''), timeout=300) as response:
        batch = json.load(response)
    if (
        len(batch.get('designs', [])) != 10
        or batch.get('provenance', {}).get('experiment') != 'arms'
    ):
        raise ValueError('existing ten-design arm recording required')
    height = round(width * 320 / 480)
    cell = height + 30
    frames = []
    font = ImageFont.load_default(size=max(12, width // 22))
    for index in range(len(batch['times_s'])):
        canvas = Image.new('RGB', (5 * width, 2 * cell + 40), '#101923')
        draw = ImageDraw.Draw(canvas)
        draw.text(
            (12, 9),
            'TEN PING-PONG MECHANISMS | kinematic concepts, not dynamics/contact validation',
            font=font,
            fill='#b3ef83',
        )
        for d, design in enumerate(batch['designs']):
            query = urlencode(dict(revision=run_id, camera=d, index=index))
            with urlopen(base + '/lab/arms/frame?' + query, timeout=300) as response:
                image = (
                    Image.open(BytesIO(response.read()))
                    .convert('RGB')
                    .resize((width, height), Image.Resampling.LANCZOS)
                )
            x, y = (d % 5) * width, 40 + (d // 5) * cell
            canvas.paste(image, (x, y))
            draw.text((x + 6, y + height + 4), design['name'], font=font, fill='white')
        frames.append(canvas.convert('P', palette=Image.Palette.ADAPTIVE, colors=128))
    durations = [
        (round((i + 1) * 100 / batch['fps']) - round(i * 100 / batch['fps'])) * 10
        for i in range(len(frames))
    ]
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(
        output, save_all=True, append_images=frames[1:], duration=durations, loop=0, disposal=2
    )
    print(
        json.dumps(
            dict(
                output=str(output),
                frames=len(frames),
                designs=10,
                run_id=run_id,
                scope='tiled existing native kinematic frames',
                bytes=output.stat().st_size,
            )
        )
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base-url', default='http://127.0.0.1:8776')
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tile-width', type=int, default=320)
    args = parser.parse_args()
    export(args.base_url, args.run_id, args.output, args.tile_width)


if __name__ == '__main__':
    main()
