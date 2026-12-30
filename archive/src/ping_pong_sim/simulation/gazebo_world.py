"""Describe the table-tennis scene for Gazebo, with the four cameras of the rally.

Standard library only, because the Gazebo container has no numerical packages.
Shapes and camera poses match the MuJoCo rally scene. The bounce and friction
numbers are placeholders for a speed test, not a calibrated contact model.
"""

import math

TABLE_LENGTH_M, TABLE_WIDTH_M, NET_HEIGHT_M = 2.74, 1.525, 0.1525
FLOOR_Z_M = -0.76
BALL_RADIUS_M, BALL_MASS_KG = 0.02, 0.0027
CAMERA_VERTICAL_FOV_RAD = math.radians(58)
CAMERA_RATE_HZ = 30
SIDE_CAMERAS = {1: (0, 1), -1: (2, 3)}
# Side: its racket's name and display color.
RACKETS = {1: ('racket', (0.8, 0.12, 0.18, 1)), -1: ('racket_negative', (0.12, 0.7, 0.8, 1))}
# Two shapes touch when they share a bit. The ball touches everything; as in the MuJoCo
# rally, a free racket touches only the ball, and not the other racket.
SCENERY, RACKET_BITS = 1, {1: 2, -1: 4}
TOUCH_TOPICS = {name: f'/ping_pong/touches/{name}' for name in ('ball', 'table')}
EVERYTHING = SCENERY | RACKET_BITS[1] | RACKET_BITS[-1]
CAMERAS = [
    # Position, then the direction it looks in. Cameras 0-1 serve side +1; 2-3 serve -1.
    ((2.25, -0.6, 0.85), (-0.75, 0.2, -0.2)),
    ((2.25, 0.6, 0.85), (-0.75, -0.2, -0.2)),
    ((-2.25, 0.6, 0.85), (0.75, -0.2, -0.2)),
    ((-2.25, -0.6, 0.85), (0.75, 0.2, -0.2)),
]


def camera_topic(index):
    return f'/ping_pong/camera_{index}'


def camera_angles(direction):
    """Pitch (positive looks down) and yaw of a Gazebo camera looking along `direction`."""
    x, y, z = direction
    return math.atan2(-z, math.hypot(x, y)), math.atan2(y, x)


def _numbers(values):
    return ' '.join(f'{value:.9g}' for value in values)


def _box(size):
    return f'<geometry><box><size>{_numbers(size)}</size></box></geometry>'


def _material(color):
    """Give a display color, as MuJoCo uses, in the linear light values Gazebo expects."""
    linear = [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in color[:3]]
    values = _numbers([*linear, 1])
    return f'<material><ambient>{values}</ambient><diffuse>{values}</diffuse></material>'


def _touching(bits):
    return f'<contact><collide_bitmask>{bits}</collide_bitmask></contact>'


def fixed_box(name, position, size, color, *, solid=True, surface=None, sensor=''):
    # Without a mask, a shape would touch everything, including the free racket.
    surface = surface or f'<surface>{_touching(SCENERY)}</surface>'
    collision = f'<collision name="c">{_box(size)}{surface}</collision>' if solid else ''
    transparency = 1 - color[3]
    return (
        f'<model name="{name}"><static>true</static><pose>{_numbers(position)} 0 0 0</pose>'
        f'<link name="link">{collision}<visual name="v">{_box(size)}{_material(color)}'
        f'<transparency>{transparency:.9g}</transparency></visual>{sensor}'
        '</link></model>'
    )


def _surface(restitution, touches=SCENERY):
    return (
        f'<surface>{_touching(touches)}<bounce>'
        f'<restitution_coefficient>{restitution}</restitution_coefficient>'
        '<threshold>0.01</threshold></bounce>'
        '<friction><ode><mu>0.3</mu><mu2>0.3</mu2></ode></friction></surface>'
    )


def _touch_sensor(name):
    """Report whatever touches the collision `c` of the same link. It does not change the physics."""
    return (
        '<sensor name="touch" type="contact"><always_on>true</always_on><contact>'
        f'<collision>c</collision><topic>{TOUCH_TOPICS[name]}</topic></contact></sensor>'
    )


def _table(sensor):
    length, width = TABLE_LENGTH_M, TABLE_WIDTH_M
    white, dark = (1, 1, 1, 1), (0.15, 0.17, 0.2, 1)
    parts = [
        fixed_box('floor', (0, 0, FLOOR_Z_M - 0.01), (16, 16, 0.02), (0.18, 0.2, 0.23, 1)),
        fixed_box(
            'table',
            (0, 0, -0.025),
            (length, width, 0.05),
            (0.025, 0.22, 0.45, 1),
            surface=_surface(0.85),
            sensor=sensor,
        ),
        fixed_box(
            'net', (0, 0, NET_HEIGHT_M / 2), (0.01, 1.6, NET_HEIGHT_M), (0.22, 0.25, 0.28, 0.65)
        ),
        fixed_box('net_top', (0, 0, NET_HEIGHT_M), (0.006, 1.6, 0.006), white),
        fixed_box('centre_line', (0, 0, 0.001), (length, 0.003, 0.002), white, solid=False),
    ]
    for sign in (-1, 1):
        side = (0, sign * (width / 2 - 0.01), 0.001)
        end = (sign * (length / 2 - 0.01), 0, 0.001)
        parts += [
            fixed_box(f'side_line_{sign}', side, (length, 0.02, 0.002), white, solid=False),
            fixed_box(f'end_line_{sign}', end, (0.02, width, 0.002), white, solid=False),
        ]
        for x in (-1.1, 1.1):
            leg = (x, 0.6 * sign, -0.405)
            parts.append(fixed_box(f'leg_{x}_{sign}', leg, (0.07, 0.07, 0.71), dark))
    return ''.join(parts)


def _ball(position, sensor):
    inertia = 2 / 3 * BALL_MASS_KG * BALL_RADIUS_M**2  # thin shell
    moments = ''.join(f'<{axis}>{inertia:.9g}</{axis}>' for axis in ('ixx', 'iyy', 'izz'))
    sphere = f'<geometry><sphere><radius>{BALL_RADIUS_M}</radius></sphere></geometry>'
    return (
        f'<model name="ball"><pose>{_numbers(position)} 0 0 0</pose><link name="link">'
        f'<inertial><mass>{BALL_MASS_KG}</mass><inertia>{moments}</inertia></inertial>'
        f'<collision name="c">{sphere}{_surface(1, EVERYTHING)}</collision>'
        f'<visual name="v">{sphere}{_material((1, 0.4, 0.05, 1))}</visual>{sensor}</link></model>'
    )


def racket_disc(side, pose=''):
    """The shape and look of a racket, whose face normal is the z axis of `pose`."""
    disc = '<geometry><cylinder><radius>0.12</radius><length>0.016</length></cylinder></geometry>'
    return (
        f'<collision name="racket">{pose}{disc}{_surface(0.86, RACKET_BITS[side])}</collision>'
        f'<visual name="racket">{pose}{disc}{_material(RACKETS[side][1])}</visual>'
    )


def _racket(side, *, moving):
    name, _ = RACKETS[side]
    position = (1.9 * side, -0.55 * side, 0.55)
    # Moved by commanded velocity; heavy, so the ball cannot push it.
    body = (
        '<gravity>false</gravity><inertial><mass>1000</mass><inertia><ixx>1000</ixx>'
        '<iyy>1000</iyy><izz>1000</izz></inertia></inertial>'
    )
    return (
        f'<model name="{name}"><static>{str(not moving).lower()}</static>'
        f'<pose>{_numbers(position)} 0 {-side * math.pi / 2:.9g} 0</pose><link name="link">'
        f'{body if moving else ""}{racket_disc(side)}</link></model>'
    )


def _camera(index, width, height, smoothing):
    position, direction = CAMERAS[index]
    pitch, yaw = camera_angles(direction)
    horizontal = 2 * math.atan(math.tan(CAMERA_VERTICAL_FOV_RAD / 2) * width / height)
    return (
        f'<model name="camera_{index}"><static>true</static>'
        f'<pose>{_numbers(position)} 0 {pitch:.9g} {yaw:.9g}</pose><link name="link">'
        f'<sensor name="camera" type="camera"><topic>{camera_topic(index)}</topic>'
        f'<update_rate>{CAMERA_RATE_HZ}</update_rate><always_on>true</always_on><camera>'
        f'<horizontal_fov>{horizontal:.9g}</horizontal_fov>'
        f'<image><width>{width}</width><height>{height}</height><format>R8G8B8</format>'
        f'<anti_aliasing>{smoothing}</anti_aliasing></image>'
        '<clip><near>0.05</near><far>30</far></clip></camera></sensor></link></model>'
    )


def world_sdf(
    *,
    cameras=(0, 1, 2, 3),
    width=640,
    height=480,
    shadows=False,
    smoothing=0,
    step_s=0.0005,
    ball=(-0.7, 0.1, 0.5),
    moving_rackets=(),
    arms=None,
    rackets=tuple(RACKETS),
    speed=1,
    additions='',
    report_touches=False,
):
    """The scene at rest, with a ball that drops onto the table and bounces.

    An add-on may move the rackets of the sides in `moving_rackets`. `arms` gives, for
    a side, the model of an arm that holds its racket. `rackets` are the sides that have
    a racket at all, and `additions` are more parts for the world. A `speed` of 0
    runs as fast as possible, for an add-on that keeps time itself. With `report_touches`,
    Gazebo tells on `TOUCH_TOPICS` what touches the ball and the table.

    Shadows and edge smoothing are off because the processor draws every picture.
    """
    arms = arms or {}
    systems = (
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
        '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
        '<render_engine>ogre2</render_engine></plugin>'
    )
    sensors = {name: _touch_sensor(name) if report_touches else '' for name in TOUCH_TOPICS}
    if report_touches:
        systems += '<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>'
    light = (
        f'<light type="directional" name="lamp"><cast_shadows>{str(shadows).lower()}'
        '</cast_shadows><pose>0 0 5 0 0 0</pose><direction>0 0 -1</direction>'
        '<diffuse>0.8 0.8 0.8 1</diffuse><specular>0.1 0.1 0.1 1</specular></light>'
    )
    return (
        '<?xml version="1.0"?><sdf version="1.10"><world name="ping_pong">'
        f'<physics name="step" type="ignored"><max_step_size>{step_s}</max_step_size>'
        f'<real_time_factor>{speed}</real_time_factor></physics>{systems}'
        '<scene><ambient>0.5 0.5 0.5 1</ambient><background>0 0 0 1</background>'
        f'<shadows>{str(shadows).lower()}</shadows></scene>{light}{_table(sensors["table"])}'
        f'{_ball(ball, sensors["ball"])}'
        f'{"".join(arms.get(side) or _racket(side, moving=side in moving_rackets) for side in rackets)}'
        f'{"".join(_camera(index, width, height, smoothing) for index in cameras)}{additions}'
        '</world></sdf>'
    )
