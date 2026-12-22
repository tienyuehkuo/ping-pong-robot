"""Threshold attainment plots for a completed convergence_study run."""

from __future__ import annotations
import argparse
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw

from ping_pong_sim.experiments.flight.convergence_backprop import font, COLORS, NAMES
from ping_pong_sim.experiments.flight.convergence_study import AXES


def attainment(rows, mode, key, axis, budgets):
    selected = [r for r in rows if r['kind'] != 'conflicting' and r['mode'] == mode]
    hits = [
        r['thresholds'][key][axis]
        for r in selected
        if 'error' not in r
        and r['thresholds'][key] is not None
        and r['thresholds'][key].get(axis) is not None
    ]
    # Solver exceptions and unreached thresholds remain in the denominator.
    return [100 * sum(hit <= budget for hit in hits) / len(selected) for budget in budgets]


def render(rows, output):
    image = Image.new('RGB', (1800, 1370), '#101b28')
    draw = ImageDraw.Draw(image)
    n = sum(r['mode'] == 'backprop' and r['kind'] != 'conflicting' for r in rows)
    draw.text((30, 20), 'HOW MANY TARGETS REACH EACH LOSS REDUCTION?', font=font(32), fill='white')
    draw.text(
        (30, 67),
        str(n)
        + ' unique feasible targets including edge cases | cumulative attainment | higher / earlier is better',
        font=font(21),
        fill='#c0cedc',
    )
    for i, mode in enumerate(COLORS):
        x = 35 + i * 500
        draw.line((x, 116, x + 40, 116), fill=COLORS[mode], width=5)
        draw.text((x + 52, 101), NAMES[mode], font=font(21), fill=COLORS[mode])
    for row, key in enumerate(['0.01', '0.0001', '1e-06']):
        for col, axis in enumerate(AXES):
            x0, y0 = 20 + col * 590, 155 + row * 370
            left, top, right, bottom = x0 + 70, y0 + 45, x0 + 558, y0 + 300
            logx = axis != 'iteration'
            grid = AXES[axis]

            def xp(x):
                lo, hi = (
                    (math.log10(grid[0]), math.log10(grid[-1])) if logx else (grid[0], grid[-1])
                )
                v = math.log10(max(grid[0], x)) if logx else x
                return left + (right - left) * (v - lo) / (hi - lo)

            def yp(y):
                return bottom - (bottom - top) * y / 100

            draw.text(
                (x0 + 8, y0 + 4), 'Loss / initial loss <= ' + key, font=font(20), fill='white'
            )
            for percent in [0, 25, 50, 75, 100]:
                yy = yp(percent)
                draw.line((left, yy, right, yy), fill='#344252')
                draw.text((x0 + 12, yy - 8), str(percent) + '%', font=font(14), fill='#b1c1d2')
            ticks = (
                [0, 20, 40, 60, 80]
                if axis == 'iteration'
                else [1, 10, 100, 1000, 2000 if axis == 'evaluations' else 2500]
            )
            for value in ticks:
                xx = xp(value)
                draw.line((xx, top, xx, bottom), fill='#253343')
                draw.text((xx - 10, bottom + 9), str(value), font=font(14), fill='#b1c1d2')
            for mode in COLORS:
                values = attainment(rows, mode, key, axis, grid)
                draw.line(
                    [(xp(x), yp(y)) for x, y in zip(grid, values)], fill=COLORS[mode], width=3
                )
            draw.line((left, top, left, bottom, right, bottom), fill='#8c9cab', width=2)
            labels = {
                'iteration': 'Major iterations',
                'evaluations': 'Objective calls (log x)',
                'elapsed_ms': 'Elapsed milliseconds (log x)',
            }
            draw.text((left + 35, bottom + 32), labels[axis], font=font(17), fill='#d8e1ea')
    draw.text(
        (30, 1290),
        'Unreached thresholds and solver exceptions stay in the denominator. No success-only timing averages or excluded failures.',
        font=font(18),
        fill='#c0cedc',
    )
    draw.text(
        (30, 1320),
        'Thresholds were fixed before the expanded run. They measure relative numerical convergence, NOT physical target accuracy.',
        font=font(18),
        fill='#c0cedc',
    )
    draw.text(
        (30, 1350),
        '100 conflicting targets excluded from these curves and reported separately. One paired run per unique case; no timing confidence interval.',
        font=font(17),
        fill='#c0cedc',
    )
    image.save(output / 'threshold-attainment.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=Path('reports/convergence-1000'))
    args = parser.parse_args()
    rows = [json.loads(line) for line in (args.input / 'metrics.jsonl').read_text().splitlines()]
    render(rows, args.input)
    stats = {}
    for mode in COLORS:
        selected = [r for r in rows if r['kind'] != 'conflicting' and r['mode'] == mode]
        stats[mode] = {
            'n': len(selected),
            'target_met': sum(r.get('independent_target_met', False) for r in selected),
            'threshold_hits': {
                key: sum(r.get('thresholds', {}).get(key) is not None for r in selected)
                for key in ['0.01', '0.0001', '1e-06']
            },
        }
    (args.input / 'attainment-summary.json').write_text(json.dumps(stats, indent=2) + chr(10))
    print(json.dumps(stats, indent=2))


if __name__ == '__main__':
    main()
