"""Record genuine solver convergence and render dependency-light Pillow plots.

python -m ping_pong_sim.experiments.flight.convergence_backprop --output reports/convergence
"""

from __future__ import annotations
import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ping_pong_sim.experiments.flight.benchmark_backprop import make_cases
from ping_pong_sim.planning.inverse_shot import SearchConfig, search_shot

COLORS = {'finite_difference': '#e89035', 'backprop': '#35b8c5'}
NAMES = {'finite_difference': 'Old: finite differences', 'backprop': 'New: backprop'}


def collect():
    cfg = SearchConfig(
        starts=1,
        max_iterations=60,
        max_evaluations=4000,
        wall_time_s=5.0,
        time_bounds=(0.1, 0.5),
        dt=0.004,
        verify_dt=0.001,
    )
    cases = make_cases(12)
    runs = []
    # Warm imports outside measured runs.
    search_shot(
        cases[0][2].position,
        cases[0][4],
        config=replace(cfg, gradient_mode='backprop', wall_time_s=0.03),
    )
    for case, kind, launch, duration, target in cases:
        for mode in (
            ['finite_difference', 'backprop']
            if case % 2 == 0
            else ['backprop', 'finite_difference']
        ):
            trace = []
            result = search_shot(
                launch.position, target, config=replace(cfg, gradient_mode=mode), trace=trace
            )
            c = result.candidate
            runs.append(
                dict(
                    case=case,
                    kind=kind,
                    mode=mode,
                    status=result.status,
                    termination=result.termination,
                    elapsed_ms=1000 * result.elapsed_s,
                    evaluations=result.evaluations,
                    gradients=result.gradient_evaluations,
                    reports=result.optimizer_reports,
                    final_cost=c.cost if c else None,
                    trace=trace,
                )
            )
    for case in range(12):
        pair = [r for r in runs if r['case'] == case]
        first = [next(t for t in r['trace'] if t['event'] == 'evaluation') for r in pair]
        if not np.array_equal(first[0]['x'], first[1]['x']):
            raise AssertionError('paired solvers started at different guesses')
        if not math.isclose(first[0]['cost'], first[1]['cost'], rel_tol=1e-12, abs_tol=1e-12):
            raise AssertionError('paired initial loss differs')
    return dict(
        config=asdict(cfg),
        runs=runs,
        scope='Pure-flight convergence. One traced run per case/backend. No timing confidence intervals.',
        loss='Best retained feasible finer-replay sum of squared normalized target errors.',
        trace_overhead='Passive list recording and callback; no extra simulator calls. Time includes tracing.',
        seed=20261202,
    )


def font(size):
    try:
        return ImageFont.truetype('DejaVuSans.ttf', size)
    except OSError:
        return ImageFont.load_default(size=size)


def series(run, axis):
    events = run['trace']
    if axis == 'iteration':
        initial = next(t for t in events if t['event'] == 'evaluation')
        events = [dict(initial, iteration=0)] + [t for t in events if t['event'] == 'iteration']
    else:
        events = [t for t in events if t['event'] == 'evaluation']
    return [(float(t[axis]), float(t['best_cost'])) for t in events if t['best_cost'] is not None]


def panel(draw, box, runs, axis, title):
    x0, y0, x1, y1 = box
    left, top, right, bottom = x0 + 80, y0 + 47, x1 - 24, y1 - 62
    draw.text((x0 + 14, y0 + 6), title, font=font(19), fill='#eef1f5')
    data = [(r, series(r, axis)) for r in runs]
    valid = [v for _, points in data for _, v in points if v > 0]
    low = max(-14, math.floor(math.log10(min(valid))))
    high = math.ceil(math.log10(max(valid)))
    if high <= low:
        high = low + 1
    xmax = max(x for _, points in data for x, _ in points) * 1.04
    xmax = max(xmax, 1.0)

    def xy(x, y):
        return (
            left + (right - left) * x / xmax,
            bottom - (bottom - top) * (math.log10(max(y, 10**low)) - low) / (high - low),
        )

    stride = max(1, math.ceil((high - low) / 5))
    for exp in range(low, high + 1, stride):
        yy = xy(0, 10**exp)[1]
        draw.line((left, yy, right, yy), fill='#344252', width=1)
        draw.text((x0 + 8, yy - 8), '1e' + str(exp), font=font(14), fill='#b1c1d2')
    for i in range(5):
        x = xmax * i / 4
        xx = xy(x, 1)[0]
        draw.line((xx, top, xx, bottom), fill='#253343', width=1)
        label = str(round(x)) if xmax > 10 else format(x, '.1f')
        draw.text((xx - 12, bottom + 9), label, font=font(14), fill='#b1c1d2')
    draw.line((left, top, left, bottom, right, bottom), fill='#8c9cab', width=2)
    for run, points in data:
        pixels = []
        for i, (x, y) in enumerate(points):
            p = xy(x, y)
            if i:
                pixels.append((p[0], pixels[-1][1]))
            pixels.append(p)
        if len(pixels) > 1:
            draw.line(pixels, fill=COLORS[run['mode']], width=3)
        if pixels:
            x, y = pixels[-1]
            draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=COLORS[run['mode']])
    xlabel = {
        'iteration': 'SLSQP major iteration',
        'evaluations': 'Objective evaluations',
        'elapsed_ms': 'Elapsed search time (ms)',
    }[axis]
    draw.text((left + 30, bottom + 32), xlabel, font=font(16), fill='#d8e1ea')


def render(data, output):
    image = Image.new('RGB', (1800, 1370), '#101b28')
    draw = ImageDraw.Draw(image)
    draw.text((34, 20), 'HOW THE SOLVERS CONVERGE', font=font(34), fill='white')
    draw.text(
        (34, 68),
        'Actual recorded loss trajectories | same targets and identical starting guesses | lower is better',
        font=font(21),
        fill='#c0cedc',
    )
    for i, mode in enumerate(COLORS):
        x = 40 + i * 410
        draw.line((x, 112, x + 42, 112), fill=COLORS[mode], width=5)
        draw.text((x + 54, 98), NAMES[mode], font=font(21), fill=COLORS[mode])
    draw.text(
        (900, 101),
        'Y-axis: best retained normalized loss (log scale)',
        font=font(19),
        fill='#d8e1ea',
    )
    for row, case in enumerate([0, 1, 2]):
        pair = [r for r in data['runs'] if r['case'] == case]
        title = {
            0: 'Placement | case 0',
            1: 'Full state | case 1',
            2: 'Conflicting goals | case 2',
        }[case]
        for col, axis in enumerate(['iteration', 'evaluations', 'elapsed_ms']):
            panel(
                draw,
                (20 + col * 590, 150 + row * 372, 600 + col * 590, 510 + row * 372),
                pair,
                axis,
                title,
            )
    draw.text(
        (35, 1280),
        'Steps show measured best-so-far updates. Dots mark solver endpoints; curves are not extended after stopping.',
        font=font(18),
        fill='#c0cedc',
    )
    draw.text(
        (35, 1310),
        'One representative case per category, chosen by case ID before tracing. See all-cases image for every target.',
        font=font(18),
        fill='#c0cedc',
    )
    draw.text(
        (35, 1340),
        '5 s ceiling / 60 iterations / 4000 evaluations. Pure predicted flight, not physical accuracy or a timing confidence interval.',
        font=font(17),
        fill='#c0cedc',
    )
    image.save(output / 'convergence-overview.png')
    image = Image.new('RGB', (1800, 1510), '#101b28')
    draw = ImageDraw.Draw(image)
    draw.text((35, 18), 'ALL 12 TARGETS | LOSS VS ELAPSED TIME', font=font(32), fill='white')
    draw.text(
        (35, 65),
        'Orange = old | cyan = backprop | log-loss axis adapts per case | dots = final recorded point',
        font=font(20),
        fill='#c0cedc',
    )
    for case in range(12):
        row, col = divmod(case, 3)
        pair = [r for r in data['runs'] if r['case'] == case]
        panel(
            draw,
            (20 + col * 590, 110 + row * 337, 600 + col * 590, 438 + row * 337),
            pair,
            'elapsed_ms',
            'Case ' + str(case) + ' | ' + pair[0]['kind'],
        )
    draw.text(
        (35, 1470),
        'Loss below 1e-14 is plotted at the floor. Tracing adds no rollouts; elapsed time includes instrumentation overhead.',
        font=font(18),
        fill='#c0cedc',
    )
    image.save(output / 'convergence-all-cases.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('reports/convergence'))
    parser.add_argument('--render-only', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / 'traces.json'
    data = json.loads(path.read_text()) if args.render_only else collect()
    if not args.render_only:
        path.write_text(json.dumps(data, indent=2, allow_nan=False) + chr(10))
    render(data, args.output)
    for r in data['runs']:
        iterations = [t for t in r['trace'] if t['event'] == 'iteration']
        print(
            r['case'],
            r['mode'],
            'iterations',
            len(iterations),
            'evaluations',
            r['evaluations'],
            'ms',
            round(r['elapsed_ms'], 2),
            'loss',
            r['final_cost'],
            r['termination'],
            r['reports'],
        )


if __name__ == '__main__':
    main()
