"""Export a small native-frame animated preview, with explicit model labels."""

import base64, io, json, urllib.request
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path('reports/calibrated-demo-2026-12-01')


def main():
    state = json.load(urllib.request.urlopen('http://127.0.0.1:8768/state', timeout=30))
    data = json.load(
        urllib.request.urlopen('http://127.0.0.1:8768/clip?camera=oblique', timeout=180)
    )
    frames = []
    font = ImageFont.load_default(size=16)
    for j, src in enumerate(data['frames'][::2]):
        im = (
            Image.open(io.BytesIO(base64.b64decode(src.split(',', 1)[1])))
            .convert('RGB')
            .resize((1000, 333))
        )
        canvas = Image.new('RGB', (1000, 395), '#101820')
        canvas.paste(im, (0, 62))
        d = ImageDraw.Draw(canvas)
        for x, name in ((12, 'baseline'), (512, 'calibrated')):
            m = state['solvers'][name]['metrics']
            err = m['landing_error']
            d.text((x, 5), name.upper() + ' · same incoming shot / target', font=font, fill='white')
            text = 'No table landing' if err is None else f'Landing error: {err * 100:.1f} cm'
            d.text(
                (x, 29),
                text + ' · clean: ' + ('YES' if m['clean_return'] else 'NO'),
                font=font,
                fill='#ffda94',
            )
        frames.append(canvas)
    ROOT.mkdir(exist_ok=True, parents=True)
    out = ROOT / 'baseline-vs-calibrated.gif'
    frames[0].save(
        out, save_all=True, append_images=frames[1:], duration=100, loop=0, optimize=True
    )
    (ROOT / 'preview-state.json').write_text(json.dumps(state, indent=2))
    print(
        json.dumps(
            {
                'path': str(out),
                'frames': len(frames),
                'bytes': out.stat().st_size,
                'shot': state['shared']['seed'],
            }
        )
    )


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
