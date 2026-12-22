"""Ten ping-pong mechanism concepts: analytic kinematic poses, not dynamics.

SI/table Z=0. Every design follows the same illustrative six-second tool path.
Joint values are prescribed/IK results, not encoder observations or feasible
motor commands. Closed-loop link lengths are checked; loads/collisions are not.
"""

from dataclasses import dataclass, asdict
import math
import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Concept:
    id: str
    name: str
    axis_count: int
    topology: str
    description: str
    advantage: str
    risk: str


CONCEPTS = (
    Concept(
        'cartesian',
        '01 · Cartesian striking gantry',
        5,
        'PPP + RR',
        'Lateral bridge, fore/aft slide and vertical tool slide with a yaw/pitch wrist.',
        'Direct mapping from predicted intercept to axis positions; wide table coverage.',
        'Nested-stage inertia, beam flex and long-axis braking clearance.',
    ),
    Concept(
        'cylindrical',
        '02 · Cylindrical sweep arm',
        5,
        'RPP + RR',
        'Rotating mast, variable-height carriage and radial telescoping boom.',
        'Sweeps both wings with a compact stationary pedestal.',
        'Yaw speed grows near the mast; telescopic bending and cable routing.',
    ),
    Concept(
        'spherical',
        '03 · Spherical telescopic striker',
        5,
        'RRP + RR',
        'Azimuth and elevation pivots point a telescopic boom toward the contact.',
        'Long reach without swinging a full-length folded elbow.',
        'Extension stiffness, radial inertia and pivot backlash.',
    ),
    Concept(
        'scara',
        '04 · SCARA with descending wrist',
        5,
        'RRP + RR, planar 2R',
        'Two horizontal rotary links sweep laterally; a vertical quill sets strike height.',
        'Planar motors need not lift the long links; good lateral sweeps.',
        'Horizontal elbow singularities, quill compliance and overhead sweep volume.',
    ),
    Concept(
        'serial6',
        '05 · Six-axis anthropomorphic arm',
        6,
        '6R, yaw/shoulder/elbow + 3R wrist',
        'Shoulder/elbow positioning and a three-axis spherical wrist.',
        'Full tool attitude and alternative poses for forehand/backhand.',
        'Configuration-dependent speed, distal inertia and self-collision.',
    ),
    Concept(
        'serial7',
        '06 · Redundant seven-axis arm',
        7,
        '7R, 3R shoulder + elbow + 3R wrist',
        'An elbow-swivel freedom changes arm posture while preserving the racket path.',
        'Can route the elbow around the table/cameras and avoid some singular poses.',
        'More moving joints, coupled redundancy planning and no guaranteed speed gain.',
    ),
    Concept(
        'fivebar',
        '07 · Five-bar parallel sweep arm',
        5,
        '2R parallel XY + PZ + RR',
        'Two driven base cranks and two passive forelinks close at a common carriage.',
        'Both positioning motors stay at the base; potentially light lateral carriage.',
        'Closed-chain singularities, restricted workspace and joint-load amplification.',
    ),
    Concept(
        'delta',
        '08 · Delta parallel striker',
        5,
        '3R parallel XYZ + RR',
        'Three driven upper arms and paired lower rods guide a level platform.',
        'Low translating mass and three-dimensional strike preparation.',
        'Large support frame, parallel singularities and limited wrist/paddle clearance.',
    ),
    Concept(
        'cable',
        '09 · Four-cable court carriage',
        7,
        '4 coupled winches + PZ + RR; 5 independent DOF',
        'Four variable-length cables position an overhead XY carriage; a quill and wrist strike below.',
        'Light long-span positioning and stationary winches.',
        'Cable tension must stay positive; stretch, sag and vibration are unmodeled.',
    ),
    Concept(
        'hexapod',
        '10 · Six-strut hexapod striking platform',
        6,
        '6-UPS parallel; 6 driven lengths',
        'Six telescopic struts move and tilt a platform carrying a rigid racket bracket.',
        'Distributed loads and direct fine pose adjustment around a compact strike zone.',
        'Limited large sweeps, strut speed/angle constraints and difficult singularity analysis.',
    ),
)
DURATION_S = 6.0
TIMES = np.array([0.0, 1.6, 2.2, 2.8, 4.1, 6.0])
POINTS = np.array(
    [
        [1.85, 0, 0.42],
        [1.90, -0.33, 0.39],
        [1.43, -0.08, 0.29],
        [1.32, 0.20, 0.34],
        [1.80, 0.36, 0.53],
        [1.85, 0, 0.42],
    ]
)
YAW = np.array([-0.1, 0.28, 0.10, -0.2, -0.28, -0.1])
PITCH = np.array([0.1, 0.18, 0.13, 0.1, 0.25, 0.1])
BLUE = (0.15, 0.65, 0.95, 1)
TEAL = (0.1, 0.85, 0.68, 1)
ORANGE = (1.0, 0.58, 0.13, 1)
GREY = (0.4, 0.45, 0.52, 1)
RED = (0.95, 0.18, 0.23, 1)


def rz(q):
    c, s = np.cos(q), np.sin(q)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def ry(q):
    c, s = np.cos(q), np.sin(q)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def unit(v):
    v = np.asarray(v, dtype=float)
    length = np.linalg.norm(v)
    if length < 1e-10:
        raise ValueError('degenerate direction')
    return v / length


def tool_target(t):
    if not math.isfinite(t) or not 0 <= t <= DURATION_S:
        raise ValueError('time outside demo')
    k = min(len(TIMES) - 2, max(0, int(np.searchsorted(TIMES, t, side='right') - 1)))
    u = (t - TIMES[k]) / (TIMES[k + 1] - TIMES[k])
    s = u**3 * (10 - 15 * u + 6 * u * u)
    point = POINTS[k] * (1 - s) + POINTS[k + 1] * s
    yaw = YAW[k] * (1 - s) + YAW[k + 1] * s
    pitch = PITCH[k] * (1 - s) + PITCH[k + 1] * s
    normal = np.array([-np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), np.sin(pitch)])
    return (
        point,
        normal,
        (
            'prepare'
            if t < 1.6
            else 'strike'
            if t < 2.2
            else 'follow-through'
            if t < 2.8
            else 'recover'
        ),
        yaw,
        pitch,
    )


def _tool_rotation(n):
    x = unit(np.cross([0, 0, 1.0], n))
    y = unit(np.cross(n, x))
    return np.column_stack((x, y, n))


def wrist_angles(normal, base):
    local = base.T @ normal
    return [float(np.arctan2(local[1], -local[0])), float(np.arcsin(np.clip(local[2], -1, 1)))]


def _elbow(base, end, l1, l2, sign=1):
    d = np.asarray(end) - base
    length = np.linalg.norm(d)
    if not abs(l1 - l2) + 1e-8 < length < l1 + l2 - 1e-8:
        raise ValueError('unreachable two-link pose')
    direction = d / length
    perp = np.array([-direction[1], direction[0], 0.0])
    along = (l1 * l1 - l2 * l2 + length * length) / (2 * length)
    return base + along * direction + sign * np.sqrt(l1 * l1 - along * along) * perp


def pose(identifier, t):
    concept = next((c for c in CONCEPTS if c.id == identifier), None)
    if concept is None:
        raise ValueError('unknown concept')
    p, n, phase, yaw, pitch = tool_target(t)
    mount = p - 0.10 * n
    parts = []
    constraints = []

    def link(a, b, r=0.028, color=BLUE, role='link'):
        a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        if np.linalg.norm(b - a) > 1e-9:
            parts.append(
                dict(
                    kind='link', a=a.tolist(), b=b.tolist(), radius=r, color=list(color), role=role
                )
            )

    def joint(a, r=0.045, color=ORANGE):
        parts.append(
            dict(
                kind='sphere',
                position=np.asarray(a).tolist(),
                radius=r,
                color=list(color),
                role='joint',
            )
        )

    def box(a, size, color=GREY):
        parts.append(
            dict(
                kind='box',
                position=np.asarray(a).tolist(),
                size=list(size),
                color=list(color),
                role='support',
            )
        )

    def fixed(a, b, length):
        constraints.append(float(abs(np.linalg.norm(np.asarray(b) - a) - length)))

    def stand(x, y, z=0.9):
        link([x, y, -0.74], [x, y, z], 0.045, GREY, 'support')
        box([x, y, -0.72], [0.14, 0.14, 0.035])

    wrist = True
    wrist_base = np.eye(3)
    if identifier == 'cartesian':
        for y in (-0.95, 0.95):
            stand(2.25, y, 1.0)
        link([2.25, -0.95, 1.0], [2.25, 0.95, 1.0], 0.055, GREY, 'rail')
        carriage = np.array([2.25, mount[1], 1.0])
        xslide = np.array([mount[0], mount[1], 1.0])
        box(carriage, [0.09, 0.08, 0.08], ORANGE)
        link(carriage, xslide, 0.045, BLUE, 'rail')
        box(xslide, [0.075, 0.075, 0.06], TEAL)
        link(xslide, mount, 0.027, TEAL, 'slide')
        joints = [*mount, yaw, pitch]
    elif identifier == 'cylindrical':
        base = np.array([2.20, 0.0, mount[2]])
        stand(2.20, 0.0, 0.95)
        box(base, [0.10, 0.10, 0.08], ORANGE)
        radial = mount - base
        radius = np.linalg.norm(radial)
        q = np.arctan2(radial[1], radial[0])
        link(base, base + 0.28 * unit(radial), 0.055, BLUE, 'outer telescope')
        link(base + 0.20 * unit(radial), mount, 0.028, TEAL, 'inner telescope')
        wrist_base = rz(q)
        joints = [q, radius, mount[2], *wrist_angles(n, wrist_base)]
    elif identifier == 'spherical':
        base = np.array([2.22, 0.0, 0.05])
        stand(2.22, 0.0, 0.05)
        d = mount - base
        radius = np.linalg.norm(d)
        joint(base, 0.075)
        link(base, base + 0.33 * unit(d), 0.06, BLUE, 'outer telescope')
        link(base + 0.24 * unit(d), mount, 0.03, TEAL, 'inner telescope')
        az = np.arctan2(d[1], d[0])
        el = np.arctan2(d[2], np.linalg.norm(d[:2]))
        wrist_base = rz(az) @ ry(-el)
        joints = [az, el, radius, *wrist_angles(n, wrist_base)]
    elif identifier == 'scara':
        base = np.array([2.20, -0.15, 0.85])
        end = np.array([mount[0], mount[1], 0.85])
        stand(*base[:2], 0.85)
        elbow = _elbow(base, end, 0.55, 0.55, 1)
        link(base, elbow, 0.05)
        link(elbow, end, 0.04, TEAL)
        link(end, mount, 0.025, TEAL, 'quill')
        for point in (base, elbow, end):
            joint(point)
        fixed(base, elbow, 0.55)
        fixed(elbow, end, 0.55)
        q1 = np.arctan2(*(elbow - base)[[1, 0]])
        q2 = np.arctan2(*(end - elbow)[[1, 0]]) - q1
        wrist_base = rz(q1 + q2)
        joints = [q1, q2, mount[2] - 0.85, *wrist_angles(n, wrist_base)]
    elif identifier in ('serial6', 'serial7'):
        base = np.array([2.22, 0.0, 0.12])
        stand(2.22, 0.0, 0.12)
        d = mount - base
        length = np.linalg.norm(d)
        l1 = l2 = 0.57
        if not abs(l1 - l2) < length < l1 + l2:
            raise ValueError('serial reach')
        if identifier == 'serial6':
            az = np.arctan2(d[1], d[0])
            elev = np.arctan2(d[2], np.linalg.norm(d[:2]))
            a = np.arccos(length / (2 * l1))
            q1 = elev + a
            q2 = -2 * a
            elbow = base + rz(az) @ np.array([l1 * np.cos(q1), 0, l1 * np.sin(q1)])
            fore = rz(az) @ ry(-(q1 + q2))
            w = Rotation.from_matrix(fore.T @ _tool_rotation(n)).as_euler('ZYX')
            joints = [az, q1, q2, *w]
        else:
            e = d / length
            u = unit(np.cross(e, [0, 0, 1.0]))
            v = np.cross(e, u)
            swivel = 0.6 * np.sin(2 * np.pi * t / DURATION_S) + 0.7
            elbow = (
                base
                + 0.5 * d
                + np.sqrt(l1 * l1 - (length / 2) ** 2) * (np.cos(swivel) * u + np.sin(swivel) * v)
            )
            upper = unit(elbow - base)
            forward = unit(mount - elbow)
            z = unit(np.cross(upper, forward))
            shoulder = np.column_stack((upper, np.cross(z, upper), z))
            q = np.arccos(np.clip(upper @ forward, -1, 1))
            fore = shoulder @ rz(q)
            joints = [
                *Rotation.from_matrix(shoulder).as_euler('ZYX'),
                q,
                *Rotation.from_matrix(fore.T @ _tool_rotation(n)).as_euler('ZYX'),
            ]
        link(base, elbow, 0.052)
        link(elbow, mount, 0.038, TEAL)
        for point in (base, elbow, mount):
            joint(point, 0.065 if point is base else 0.05)
        fixed(base, elbow, l1)
        fixed(elbow, mount, l2)
    elif identifier == 'fivebar':
        end = np.array([mount[0], mount[1], 0.80])
        angles = []
        for index, y in enumerate((-0.72, 0.72)):
            base = np.array([2.17, y, 0.80])
            stand(2.17, y, 0.80)
            elbow = _elbow(base, end, 0.58, 0.73, 1 if index == 0 else -1)
            link(base, elbow, 0.04, BLUE)
            link(elbow, end, 0.025, TEAL)
            for point in (base, elbow):
                joint(point)
            fixed(base, elbow, 0.58)
            fixed(elbow, end, 0.73)
            angles.append(np.arctan2(*(elbow - base)[[1, 0]]))
        joint(end)
        link(end, mount, 0.025, TEAL, 'quill')
        joints = [*angles, mount[2] - 0.80, yaw, pitch]
    elif identifier == 'delta':
        centre = np.array([1.90, 0.0, 1.28])
        angles = []
        for y in (-0.95, 0.95):
            stand(2.55, y, 1.28)
        link([2.55, -0.95, 1.28], [2.55, 0.95, 1.28], 0.04, GREY, 'support')
        anchors = []
        for q in np.arange(3) * 2 * np.pi / 3:
            radial = np.array([np.cos(q), np.sin(q), 0.0])
            tangent = np.array([-np.sin(q), np.cos(q), 0.0])
            base = centre + 0.52 * radial
            target = mount + 0.12 * radial
            link([2.55, 0, 1.28], base, 0.035, GREY, 'support')
            anchors.append(target)
            d = target - base
            A = d @ radial
            B = -d[2]
            C = (d @ d + 0.36**2 - 1.05**2) / (2 * 0.36)
            ratio = C / np.hypot(A, B)
            if abs(ratio) > 1:
                raise ValueError('delta reach')
            angle = np.arctan2(B, A) - np.arccos(ratio)
            elbow = base + 0.36 * (np.cos(angle) * radial - np.array([0, 0, np.sin(angle)]))
            link(base, elbow, 0.035, BLUE)
            joint(base)
            joint(elbow, 0.03)
            for sign in (-1, 1):
                offset = 0.025 * sign * tangent
                link(elbow + offset, target + offset, 0.012, TEAL, 'parallelogram rod')
                fixed(elbow + offset, target + offset, 1.05)
            fixed(base, elbow, 0.36)
            angles.append(angle)
        for i in range(3):
            link(anchors[i], anchors[(i + 1) % 3], 0.018, ORANGE, 'platform')
        joints = [*angles, yaw, pitch]
    elif identifier == 'cable':
        anchors = [
            np.array([x, y, 1.05])
            for x, y in ((1.05, -0.90), (2.35, -0.90), (2.35, 0.90), (1.05, 0.90))
        ]
        carriage = np.array([mount[0], mount[1], 1.05])
        for anchor in anchors:
            stand(*anchor[:2], 1.05)
        for i, anchor in enumerate(anchors):
            link(anchor, anchors[(i + 1) % 4], 0.035, GREY, 'frame')
            joint(anchor, 0.06)
            link(anchor, carriage, 0.008, ORANGE, 'cable')
        box(carriage, [0.075, 0.075, 0.04], TEAL)
        link(carriage, mount, 0.025, TEAL, 'quill')
        joints = [*[np.linalg.norm(carriage - a) for a in anchors], mount[2] - 1.05, yaw, pitch]
    else:  # six actuated strut lengths; no extra active wrist
        wrist = False
        axis_x = -n
        axis_y = unit(np.cross([0, 0, 1.0], axis_x))
        axis_z = np.cross(axis_x, axis_y)
        rotation = np.column_stack((axis_x, axis_y, axis_z))
        platform = p - rotation @ np.array([-0.22, 0, 0.10])
        centre = np.array([2.12, 0.0, -0.57])
        joints = []
        tops = []
        bases = []
        for qa, qb in zip(
            np.deg2rad([-10, 10, 110, 130, 230, 250]), np.deg2rad([50, 70, 170, 190, 290, 310])
        ):
            base = centre + 0.58 * np.array([np.cos(qa), np.sin(qa), 0.0])
            top = platform + rotation @ (0.18 * np.array([np.cos(qb), np.sin(qb), 0.0]))
            bases.append(base)
            tops.append(top)
            joint(base, 0.035)
            joint(top, 0.03)
            mid = base + 0.58 * (top - base)
            link(base, mid, 0.035, BLUE, 'outer strut')
            link(base + 0.42 * (top - base), top, 0.018, TEAL, 'inner strut')
            joints.append(np.linalg.norm(top - base))
        for i in range(6):
            link(bases[i], bases[(i + 1) % 6], 0.025, GREY, 'base')
            link(tops[i], tops[(i + 1) % 6], 0.018, ORANGE, 'platform')
        for top in tops:
            link(top, platform, 0.012, ORANGE, 'platform')
        link(platform, p - 0.02 * n, 0.028, TEAL, 'rigid racket bracket')
    if wrist:
        joint(mount, 0.043, ORANGE)
        link(mount, p - 0.015 * n, 0.02, GREY, 'tool mount')
        # Visible gimbal pivot axes; joint rates/torques are not modeled.
        axis = wrist_base[:, 2]
        link(mount - 0.045 * axis, mount + 0.045 * axis, 0.012, ORANGE, 'wrist yaw')
        transverse = unit(np.cross(axis, n))
        pivot = mount + 0.035 * n
        link(pivot - 0.05 * transverse, pivot + 0.05 * transverse, 0.012, TEAL, 'wrist pitch')
    parts.append(
        dict(
            kind='racket',
            position=p.tolist(),
            normal=n.tolist(),
            radius=0.12,
            half_thickness=0.008,
            color=list(RED),
            role='racket',
        )
    )
    joints = np.asarray(joints, dtype=float)
    if len(joints) != concept.axis_count or not np.isfinite(joints).all():
        raise ValueError('invalid actuation state')
    return dict(
        time_s=float(t),
        racket_position=p.tolist(),
        racket_normal=n.tolist(),
        joints=joints.tolist(),
        phase=phase,
        parts=parts,
        max_link_closure_error_m=max(constraints, default=0.0),
        constraints_checked=len(constraints),
    )


def catalog():
    return [asdict(c) for c in CONCEPTS]
