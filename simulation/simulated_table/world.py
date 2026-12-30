"""Describe the scene for Gazebo: table, net, ball and cameras. The arms are added later.

The sizes are those of a real table. The bounce and friction numbers are assumptions, not measured
on real material.
"""

import math

TABLE_LENGTH_M, TABLE_WIDTH_M, NET_HEIGHT_M = 2.74, 1.525, 0.1525
FLOOR_Z_M = -0.76
BALL_RADIUS_M, BALL_MASS_KG = 0.02, 0.0027
BALL_START_M = (-0.7, 0.1, 0.5)  # The add-on moves it from here to the first serve.
CAMERA_VERTICAL_FOV_RAD = math.radians(58)
CAMERA_RATE_HZ = 30
CAMERA_WIDTH, CAMERA_HEIGHT = 640, 480
CAMERA_COLOR = (0.7, 0.7, 0.72, 1)  # Light, to stand out from the dark room.
SIDE_CAMERAS = {1: (0, 1), -1: (2, 3)}
TOUCH_TOPICS = {name: f'/ping_pong/touches/{name}' for name in ('ball', 'table')}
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
    """Give a usual display color in the linear light values that Gazebo expects."""
    linear = [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in color[:3]]
    values = _numbers([*linear, 1])
    return f'<material><ambient>{values}</ambient><diffuse>{values}</diffuse></material>'


def fixed_box(name, position, size, color, *, solid=True, surface='', sensor=''):
    collision = f'<collision name="c">{_box(size)}{surface}</collision>' if solid else ''
    transparency = 1 - color[3]
    return (
        f'<model name="{name}"><static>true</static><pose>{_numbers(position)} 0 0 0</pose>'
        f'<link name="link">{collision}<visual name="v">{_box(size)}{_material(color)}'
        f'<transparency>{transparency:.9g}</transparency></visual>{sensor}'
        '</link></model>'
    )


def _surface(restitution):
    return (
        '<surface><bounce>'
        f'<restitution_coefficient>{restitution}</restitution_coefficient>'
        '<threshold>0.01</threshold></bounce>'
        '<friction><ode><mu>0.3</mu><mu2>0.3</mu2></ode></friction></surface>'
    )


def _touch_sensor(name):
    """Report whatever touches the collision `c` of the same link, without changing the physics."""
    return (
        '<sensor name="touch" type="contact"><always_on>true</always_on><contact>'
        f'<collision>c</collision><topic>{TOUCH_TOPICS[name]}</topic></contact></sensor>'
    )


def _table():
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
            sensor=_touch_sensor('table'),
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


def _ball():
    inertia = 2 / 3 * BALL_MASS_KG * BALL_RADIUS_M**2  # thin shell
    moments = ''.join(f'<{axis}>{inertia:.9g}</{axis}>' for axis in ('ixx', 'iyy', 'izz'))
    sphere = f'<geometry><sphere><radius>{BALL_RADIUS_M}</radius></sphere></geometry>'
    return (
        f'<model name="ball"><pose>{_numbers(BALL_START_M)} 0 0 0</pose><link name="link">'
        f'<inertial><mass>{BALL_MASS_KG}</mass><inertia>{moments}</inertia></inertial>'
        f'<collision name="c">{sphere}{_surface(1)}</collision>'
        f'<visual name="v">{sphere}{_material((1, 0.4, 0.05, 1))}</visual>'
        f'{_touch_sensor("ball")}</link></model>'
    )


def _camera_looks():
    """A camera's body and lens. They end at its viewpoint, so it does not see itself."""
    body = _box((0.05, 0.1, 0.06))
    lens = '<cylinder><radius>0.02</radius><length>0.02</length></cylinder>'
    return (
        f'<visual name="body"><pose>-0.045 0 0 0 0 0</pose>{body}{_material(CAMERA_COLOR)}</visual>'
        f'<visual name="lens"><pose>-0.01 0 0 0 {math.pi / 2:.9g} 0</pose>'
        f'<geometry>{lens}</geometry>{_material((0.02, 0.02, 0.03))}</visual>'
    )


def _camera_stand(index):
    """A post from the floor to the camera's body. Only to be seen: nothing can touch it."""
    (x, y, z), (ahead, aside, _) = CAMERAS[index]
    back = 0.045 / math.hypot(ahead, aside)
    place = (x - back * ahead, y - back * aside, (z + FLOOR_Z_M) / 2)
    size = (0.03, 0.03, z - FLOOR_Z_M)
    return fixed_box(f'camera_{index}_stand', place, size, CAMERA_COLOR, solid=False)


def _camera(index):
    position, direction = CAMERAS[index]
    pitch, yaw = camera_angles(direction)
    horizontal = 2 * math.atan(math.tan(CAMERA_VERTICAL_FOV_RAD / 2) * CAMERA_WIDTH / CAMERA_HEIGHT)
    return (
        f'<model name="camera_{index}"><static>true</static>'
        f'<pose>{_numbers(position)} 0 {pitch:.9g} {yaw:.9g}</pose><link name="link">'
        f'{_camera_looks()}'
        f'<sensor name="camera" type="camera"><topic>{camera_topic(index)}</topic>'
        f'<update_rate>{CAMERA_RATE_HZ}</update_rate><always_on>true</always_on><camera>'
        f'<horizontal_fov>{horizontal:.9g}</horizontal_fov>'
        f'<image><width>{CAMERA_WIDTH}</width><height>{CAMERA_HEIGHT}</height>'
        '<format>R8G8B8</format>'
        '<anti_aliasing>0</anti_aliasing></image>'
        '<clip><near>0.05</near><far>30</far></clip></camera></sensor></link></model>'
        f'{_camera_stand(index)}'
    )


def world_sdf(*, cameras, step_s, additions=''):
    """The scene at rest, seen by the cameras with these numbers. `additions` are more parts for it.

    It runs as fast as possible, because the ball's add-on keeps time. Gazebo tells on
    `TOUCH_TOPICS` what touches the ball and the table. Shadows and edge smoothing are off
    because the processor draws every picture.
    """
    systems = (
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
        '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
        '<render_engine>ogre2</render_engine></plugin>'
        '<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>'
    )
    light = (
        '<light type="directional" name="lamp"><cast_shadows>false</cast_shadows>'
        '<pose>0 0 5 0 0 0</pose><direction>0 0 -1</direction>'
        '<diffuse>0.8 0.8 0.8 1</diffuse><specular>0.1 0.1 0.1 1</specular></light>'
    )
    return (
        '<?xml version="1.0"?><sdf version="1.10"><world name="ping_pong">'
        f'<physics name="step" type="ignored"><max_step_size>{step_s}</max_step_size>'
        f'<real_time_factor>0</real_time_factor></physics>{systems}'
        '<scene><ambient>0.5 0.5 0.5 1</ambient><background>0 0 0 1</background>'
        f'<shadows>false</shadows></scene>{light}{_table()}{_ball()}'
        f'{"".join(map(_camera, cameras))}{additions}</world></sdf>'
    )
