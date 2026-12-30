"""Seeded contact-predictor GIF: analytic gravity-only arcs around one impact.

This is NOT MuJoCo playback or a measured contact-force simulation. The same
impact map used by the API supplies all outgoing velocity/spin values.
"""

from dataclasses import dataclass
from pathlib import Path
import argparse
import json
import math

import numpy as np
from PIL import Image, ImageColor, ImageDraw, ImageFont

from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.physics.surface_contact import (
    ContactLaw,
    ContactResult,
    SurfaceContact,
    predict_contact,
)

GRAVITY = np.array([0.0, 0.0, -9.81])
IMPACT_CENTER = np.array([0.0, 0.0, RADIUS])
HALF_WINDOW = 0.1
SIZE = (960, 640)
INCOMING = '#59d9ff'
OUTGOING = '#ffbc69'
SPIN = '#d39bff'


@dataclass(frozen=True)
class ImpactCase:
    index: int
    velocity: np.ndarray
    spin: np.ndarray
    result: ContactResult


def sample_cases(seed=7, count=6, restitution=0.8, friction=0.3):
    """Random states *at impact*, without regime selection or rejection."""
    if not isinstance(count, int) or not 1 <= count <= 50:
        raise ValueError('count must be an integer in [1, 50]')
    law = ContactLaw(restitution, friction)
    if restitution < 0.3:
        raise ValueError(
            'This single-impact display requires restitution >= 0.3 to avoid a second contact'
        )
    rng = np.random.default_rng(seed)
    cases = []
    for i in range(count):
        angle, speed = rng.uniform(-np.pi, np.pi), rng.uniform(0.5, 7)
        v = np.array([speed * np.cos(angle), speed * np.sin(angle), -rng.uniform(2, 8)])
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        w = axis * rng.uniform(0, 350)
        result = predict_contact(v, w, SurfaceContact(), law)
        cases.append(ImpactCase(i + 1, v, w, result))
    return cases


def state_at(case, t):
    """Continuous center position; contact changes v and spin at t=0 exactly.

    Gravity-only arcs are anchored at known impact state, not collision-detected.
    Spin is held constant in flight; no drag, Magnus force or spin decay.
    """
    if not math.isfinite(t) or abs(t) > HALF_WINDOW + 1e-12:
        raise ValueError('time outside the single-impact display window')
    v, w = (case.velocity, case.spin) if t < 0 else (case.result.velocity, case.result.spin)
    return IMPACT_CENTER + v * t + 0.5 * GRAVITY * t * t, v + GRAVITY * t, w


def orientation_at(case, t):
    """Continuous painted-ball orientation, integrating the actual world spin."""
    w = case.spin if t < 0 else case.result.spin
    angle = float(np.linalg.norm(w)) * t
    if angle == 0:
        return np.eye(3)
    axis = w / np.linalg.norm(w)
    x, y, z = axis
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)


def _font(size):
    for name in ('/usr/share/fonts/truetype/freefont/FreeSans.ttf', 'DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


ANGLE, ELEVATION = math.radians(38), math.radians(28)
RIGHT = np.array([math.cos(ANGLE), -math.sin(ANGLE), 0.0])
UP = np.array(
    [
        math.sin(ANGLE) * math.sin(ELEVATION),
        math.cos(ANGLE) * math.sin(ELEVATION),
        math.cos(ELEVATION),
    ]
)
VIEW = np.cross(RIGHT, UP)


def project(point):
    p = np.asarray(point)
    return (int(round(310 + 220 * np.dot(RIGHT, p))), int(round(410 - 220 * np.dot(UP, p))))


def _line3(draw, points, color, width=2):
    draw.line([project(p) for p in points], fill=color, width=width)


def _arrow(draw, start, vector, color):
    a, b = np.array(project(start)), np.array(project(start + vector))
    draw.line([tuple(a), tuple(b)], fill=color, width=3)
    delta = b - a
    length = np.linalg.norm(delta)
    if length > 1:
        direction = delta / length
        side = np.array([-direction[1], direction[0]])
        draw.polygon(
            [tuple(b), tuple(b - 10 * direction + 4 * side), tuple(b - 10 * direction - 4 * side)],
            fill=color,
        )


def _vec(value):
    return '(' + ', '.join(f'{v:+.1f}' for v in value) + ')'


def render_frame(case, t, *, restitution=0.8, friction=0.3, total=6):
    image = Image.new('RGB', SIZE, '#101923')
    d = ImageDraw.Draw(image)

    def text(x, y, content, color='#e9f0f7', size=18):
        d.text((x, y), content, fill=color, font=_font(size))

    text(24, 16, 'ONE POINT. DIFFERENT SHOTS.', size=26)
    text(
        24,
        51,
        'Shared contact predictor | fixed surface | randomized incident velocity + spin',
        '#a7b8ca',
        16,
    )
    d.rounded_rectangle((18, 88, 610, 550), radius=16, fill='#152330', outline='#324455')
    # Stationary plane, with the same marked physical point in every case.
    corners = [(-0.9, -0.9, 0), (0.9, -0.9, 0), (0.9, 0.9, 0), (-0.9, 0.9, 0)]
    d.polygon([project(p) for p in corners], fill='#203d40', outline='#507b7b')
    for q in np.linspace(-0.9, 0.9, 7):
        _line3(d, [(q, -0.9, 0), (q, 0.9, 0)], '#315255', 1)
        _line3(d, [(-0.9, q, 0), (0.9, q, 0)], '#315255', 1)
    for axis, label, color in [
        (np.array([0.3, 0, 0]), 'x', '#ee8f95'),
        (np.array([0, 0.3, 0]), 'y', '#8bd49c'),
        (np.array([0, 0, 0.3]), 'n / z', '#b4c8e3'),
    ]:
        _arrow(d, np.zeros(3), axis, color)
        text(*project(axis), label, color, 13)
    x, y = project([0, 0, 0])
    d.ellipse((x - 7, y - 4, x + 7, y + 4), outline='#ffffff', width=2)
    text(36, 105, f'Ball {case.index}/{total}   |   t = {t * 1000:+.0f} ms', size=20)
    phase = 'INCOMING' if t < 0 else ('IMPACT' if t == 0 else 'OUTGOING')
    text(36, 135, phase, INCOMING if t < 0 else OUTGOING, 17)
    for start, stop, color in [(-HALF_WINDOW, 0, INCOMING), (0, HALF_WINDOW, OUTGOING)]:
        points = [state_at(case, q)[0] for q in np.linspace(start, stop, 45)]
        _line3(d, points, color, 2)
    p, v, w = state_at(case, t)
    color = INCOMING if t < 0 else OUTGOING
    _arrow(d, p, v * 0.035, color)
    _arrow(d, p, w * 0.0008, SPIN)
    x, y = project(p)
    radius = 220 * RADIUS
    d.ellipse((x - radius, y - radius, x + radius, y + radius), fill='#fff5d7', outline='#ffffff')
    # A real orientation cue, not an animated stripe with invented spin speed.
    orientation = orientation_at(case, t)
    for axis in (0, 1):
        for q in np.linspace(0, 2 * np.pi, 44, endpoint=False):
            local = np.zeros(3)
            local[(axis + 1) % 3], local[(axis + 2) % 3] = np.cos(q), np.sin(q)
            offset = orientation @ local * RADIUS
            if np.dot(offset, VIEW) > 0:
                a, b = project(p + offset)
                d.point((a, b), fill='#79589b')
    if t == 0:
        d.ellipse((x - 17, y - 17, x + 17, y + 17), outline='#ffe59a', width=3)
    # Separate magnified orientation cue; it never changes the scene geometry.
    cx, cy, zoom = 517, 226, 6
    rr = radius * zoom
    d.ellipse((cx - rr, cy - rr, cx + rr, cy + rr), fill='#fff5d7', outline='#ffffff')
    for axis in (0, 1):
        for q in np.linspace(0, 2 * np.pi, 180, endpoint=False):
            local = np.zeros(3)
            local[(axis + 1) % 3], local[(axis + 2) % 3] = np.cos(q), np.sin(q)
            offset = orientation @ local
            if np.dot(offset, VIEW) > 0:
                a = cx + rr * np.dot(RIGHT, offset)
                b = cy - rr * np.dot(UP, offset)
                d.ellipse((a - 1, b - 1, a + 1, b + 1), fill='#79589b')
    text(447, 267, 'Ball orientation (6x)', '#a7b8ca', 14)
    text(36, 515, 'Cyan: incoming   Amber: outgoing   Purple: spin axis', '#c7d5e3', 15)
    text(632, 95, case.result.regime.replace('_', ' ').upper(), '#ffe0a5', 20)
    text(632, 128, f'e = {restitution:.2f}    friction = {friction:.2f}', '#a7b8ca', 17)
    y = 170
    for label, before, after, unit in [
        ('Velocity', case.velocity, case.result.velocity, 'm/s'),
        ('Spin', case.spin, case.result.spin, 'rad/s'),
    ]:
        text(632, y, label + '  [' + unit + ']', size=19)
        text(632, y + 29, 'in   ' + _vec(before), INCOMING, 17)
        text(632, y + 55, 'out ' + _vec(after), OUTGOING, 17)
        y += 100
    text(632, 378, 'Contact slip  [m/s]', size=19)
    text(
        632,
        408,
        f'{np.linalg.norm(case.result.slip_before):.2f}  ->  {np.linalg.norm(case.result.slip_after):.2f}',
        size=22,
    )
    text(632, 452, f'Normal impulse: {case.result.normal_impulse * 1000:.2f} mN s', size=16)
    text(
        632,
        478,
        f'Friction impulse: {np.linalg.norm(case.result.tangential_impulse) * 1000:.2f} mN s',
        size=16,
    )
    text(24, 568, 'Slow motion: 0.10x during flight; brief hold at instantaneous impact.', size=17)
    text(
        24,
        594,
        'Gravity-only arcs. Generic coefficients, NOT measured table/rubber behavior.',
        '#a7b8ca',
        16,
    )
    text(
        24,
        616,
        'Arrows: velocity 0.035 m per m/s; spin 0.0008 m per rad/s. No force-history simulation.',
        '#a7b8ca',
        14,
    )
    return image


def export_demo(path, *, seed=7, count=6, restitution=0.8, friction=0.3, fps=20):
    if fps not in (5, 10, 20, 25, 50):
        raise ValueError('GIF timing requires fps in {5,10,20,25,50}')
    cases = sample_cases(seed, count, restitution, friction)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    frames, durations = [], []
    # Exactly include t=0; physical dt is 0.1/fps for 0.10x playback.
    times = np.linspace(-HALF_WINDOW, HALF_WINDOW, 2 * fps + 1)
    palette = None
    for case in cases:
        for t in times:
            frame = render_frame(
                case, float(t), restitution=restitution, friction=friction, total=count
            )
            if palette is None:
                frame = frame.quantize(colors=128)
                palette = frame.copy()
                colors = palette.getpalette()
                # Reserve overlay colors even if a first-frame spin is tiny.
                for i, color in enumerate((INCOMING, OUTGOING, SPIN, '#79589b')):
                    colors[(124 + i) * 3 : (125 + i) * 3] = ImageColor.getrgb(color)
                palette.putpalette(colors)
            frame = frame.convert('RGB').quantize(palette=palette, dither=Image.Dither.NONE)
            frames.append(frame)
            durations.append(450 if t == 0 else (550 if t == times[-1] else round(1000 / fps)))
    frames[0].save(
        path,
        save_all=True,
        append_images=frames[1:],
        duration=durations,
        loop=0,
        optimize=True,
        disposal=1,
    )
    report = dict(
        seed=seed,
        restitution=restitution,
        friction=friction,
        model='instantaneous rigid sphere-plane; gravity-only flight',
        surface_contact_point=[0, 0, 0],
        ball_radius=RADIUS,
        velocity_arrow_scale=0.035,
        spin_arrow_scale=0.0008,
        fps=fps,
        flight_playback_speed=0.1,
        frames=len(frames),
        cases=[],
    )
    for c in cases:
        report['cases'].append(
            dict(
                index=c.index,
                velocity_in=c.velocity.tolist(),
                spin_in=c.spin.tolist(),
                velocity_out=c.result.velocity.tolist(),
                spin_out=c.result.spin.tolist(),
                regime=c.result.regime,
                normal_impulse=c.result.normal_impulse,
                tangential_impulse=c.result.tangential_impulse.tolist(),
                slip_before=c.result.slip_before.tolist(),
                slip_after=c.result.slip_after.tolist(),
            )
        )
    path.with_suffix('.json').write_text(json.dumps(report, indent=2) + chr(10))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('results/contact-demo.gif'))
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--balls', type=int, default=6)
    parser.add_argument('--restitution', type=float, default=0.8)
    parser.add_argument('--friction', type=float, default=0.3)
    parser.add_argument('--fps', type=int, default=20)
    args = parser.parse_args()
    report = export_demo(
        args.output,
        seed=args.seed,
        count=args.balls,
        restitution=args.restitution,
        friction=args.friction,
        fps=args.fps,
    )
    print(
        json.dumps(
            dict(
                output=str(args.output),
                frames=report['frames'],
                regimes=[c['regime'] for c in report['cases']],
            )
        )
    )


if __name__ == '__main__':
    main()
