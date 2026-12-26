"""Native regulation-size table scene. Truth is rendering/scoring only."""

import numpy as np
from ping_pong_sim.physics.ball_physics import Aerodynamics, MASS, INERTIA, RADIUS
from ping_pong_sim.physics.world_profile import WORLD_PROFILE
from ping_pong_sim.perception.camera_bearing import CameraCalibration
from ping_pong_sim.estimation.multiview_bearing import Observer


def scene_xml():
    tags = []
    for i, y in enumerate((-0.6, 0.6)):
        pos = np.array([2.25, y, 0.85])
        forward = np.array([0.0, 0.0, 0.25]) - pos
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, forward)
        values = lambda v: ' '.join(map(str, v))
        tags.append(
            f'<camera name="sensor{i}" pos="{values(pos)}" xyaxes="{values(np.r_[right, up])}" fovy="58"/>'
        )
        tags.append(
            f'<geom name="camera_marker{i}" type="box" pos="{values(pos)}" size=".07 .045 .04" rgba=".18 .22 .28 1" contype="0" conaffinity="0"/>'
        )
    legs = ''.join(
        f'<geom type="box" pos="{x} {y} -.405" size=".035 .035 .355" rgba=".15 .17 .2 1"/>'
        for x in (-1.1, 1.1)
        for y in (-0.6, 0.6)
    )
    return f'''<mujoco><option timestep="{WORLD_PROFILE.timestep_s}" gravity="0 0 -9.81" integrator="implicitfast"/>
<visual><global offwidth="960" offheight="640"/><headlight ambient=".5 .5 .5" diffuse=".7 .7 .7"/></visual>
<worldbody><light pos="0 0 5"/><geom name="floor" type="plane" pos="0 0 -.76" size="8 8 .01" rgba=".18 .2 .23 1"/>
<geom name="table" type="box" pos="0 0 -.025" size="1.37 .7625 .025" rgba=".025 .22 .45 1"/>
{legs}
<geom type="box" pos="0 -.7525 .001" size="1.37 .01 .001" rgba="1 1 1 1" contype="0" conaffinity="0"/>
<geom type="box" pos="0 .7525 .001" size="1.37 .01 .001" rgba="1 1 1 1" contype="0" conaffinity="0"/>
<geom type="box" pos="-1.36 0 .001" size=".01 .7625 .001" rgba="1 1 1 1" contype="0" conaffinity="0"/>
<geom type="box" pos="1.36 0 .001" size=".01 .7625 .001" rgba="1 1 1 1" contype="0" conaffinity="0"/>
<geom type="box" pos="0 0 .001" size="1.37 .0015 .001" rgba="1 1 1 1" contype="0" conaffinity="0"/>
<geom name="net" type="box" pos="0 0 .07625" size=".005 .80 .07625" rgba=".22 .25 .28 .65"/>
<geom type="capsule" fromto="0 -.8 .1525 0 .8 .1525" size=".003" rgba="1 1 1 1"/>
{''.join(tags)}
<body name="ball"><freejoint/><inertial pos="0 0 0" mass="{MASS}" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/><geom name="ball" type="sphere" size="{RADIUS}" rgba="1 .4 .05 1"/></body>
</worldbody><contact>{WORLD_PROFILE.table_pair()}</contact></mujoco>'''


FLIGHT_FAMILIES = (
    ('Standard drive', 0.35, 4.8, 2.0, 0.0, 0.0, (0.0, 25.0, 0.0)),
    ('Fast low drive', 0.25, 9.0, 2.3, 0.0, 0.0, (0.0, 45.0, 0.0)),
    ('High slow lob', 0.45, 3.0, 4.2, 0.0, 0.0, (0.0, -25.0, 0.0)),
    ('Wide diagonal left to right', 0.45, 5.8, 2.5, -0.60, 2.8, (0.0, 20.0, 0.0)),
    ('Wide diagonal right to left', 0.45, 5.8, 2.5, 0.60, -2.8, (0.0, 20.0, 0.0)),
    ('High descending flight', 1.25, 4.2, -0.2, -0.25, 0.8, (0.0, -30.0, 0.0)),
    ('Strong topspin', 0.65, 6.5, 2.4, 0.25, -0.4, (0.0, 220.0, 0.0)),
    ('Strong sidespin', 0.55, 5.5, 2.4, -0.30, 0.5, (0.0, 0.0, 240.0)),
)


# Deliberate scenario definition, independent of controller predictions/results.
# Bounded variations are drawn once, never rejected/resampled to manufacture hits.
RECEIVE_FAMILIES_V1 = (
    ('Table receive · standard', 0.45, 3.2, 1.8, 0.0, 0.0, (0.0, 25.0, 0.0)),
    ('Table receive · faster', 0.40, 3.8, 1.5, 0.0, 0.0, (0.0, 35.0, 0.0)),
    ('Table receive · higher', 0.55, 2.8, 2.0, 0.0, 0.0, (0.0, -15.0, 0.0)),
    ('Table receive · diagonal L→R', 0.45, 3.3, 1.7, -0.2, 0.45, (0.0, 20.0, 0.0)),
    ('Table receive · diagonal R→L', 0.45, 3.3, 1.7, 0.2, -0.45, (0.0, 20.0, 0.0)),
    ('Table receive · descending', 0.80, 3.5, 0.2, -0.1, 0.15, (0.0, -15.0, 0.0)),
    ('Table receive · topspin', 0.45, 3.5, 1.9, 0.1, -0.1, (0.0, 60.0, 0.0)),
    ('Table receive · sidespin', 0.45, 3.2, 1.8, -0.1, 0.1, (0.0, 0.0, 60.0)),
)

RECEIVE_FAMILIES = (
    ('Table receive · standard drive', 0.45, 3.3, 1.6, 0.0, 0.0, (0.0, 25.0, 0.0)),
    ('Table receive · fast low drive', 0.30, 5.0, 1.35, 0.0, 0.0, (0.0, 40.0, 0.0)),
    ('Table receive · high arc', 0.65, 3.2, 1.8, 0.0, 0.0, (0.0, -20.0, 0.0)),
    ('Table receive · wide crosscourt L→R', 0.45, 3.6, 1.6, -0.50, 1.5, (0.0, 20.0, 0.0)),
    ('Table receive · wide crosscourt R→L', 0.45, 3.6, 1.6, 0.50, -1.5, (0.0, 20.0, 0.0)),
    ('Table receive · high descending', 1.15, 3.8, -0.45, -0.25, 0.2, (0.0, -15.0, 0.0)),
    ('Table receive · strong topspin', 0.50, 4.0, 1.8, 0.25, -0.2, (0.0, 120.0, 0.0)),
    ('Table receive · strong sidespin', 0.45, 3.5, 1.6, -0.25, 0.3, (0.0, 0.0, 120.0)),
    ('Table receive · short backspin', 0.40, 3.1, 1.6, 0.15, -0.2, (0.0, -70.0, 0.0)),
    ('Table receive · deep drive', 0.45, 5.1, 1.5, -0.15, 0.2, (0.0, 25.0, 0.0)),
    ('Table receive · wide left lane', 0.50, 3.5, 1.5, -0.48, 0.0, (0.0, 35.0, 0.0)),
    ('Table receive · wide right lane', 0.50, 3.5, 1.5, 0.48, 0.0, (0.0, 35.0, 0.0)),
)


def receive_gallery(config):
    """One selection shared by capture, execution and exported metadata."""
    if not config.receive_after_bounce or config.launch_set == 'stress':
        return False
    return 'v1' if config.launch_set == 'receive_v1' else True


def flight_info(seed, index, *, receive=False):
    p, v, spin = launch(seed, index, receive=receive)
    families = (
        (RECEIVE_FAMILIES_V1 if receive == 'v1' else RECEIVE_FAMILIES)
        if receive
        else FLIGHT_FAMILIES
    )
    return dict(
        family=index // 2 % len(families),
        launch_set='table_receive' if receive else 'stress',
        gallery_version=('v1' if receive == 'v1' else 'v2') if receive else 'stress_v1',
        name=families[index // 2 % len(families)][0],
        position_m=p.tolist(),
        velocity_m_s=v.tolist(),
        spin_rad_s=spin.tolist(),
        speed_m_s=float(np.linalg.norm(v)),
        families=[s[0] for s in families],
    )


def launch(seed, index, *, receive=False):
    rng = np.random.default_rng([seed, index // 2, 920])
    sign = 1 if index % 2 == 0 else -1
    if receive == 'v1':
        _, z, speed, vz, y, vy, spin = RECEIVE_FAMILIES_V1[index // 2 % len(RECEIVE_FAMILIES_V1)]
        return (
            np.array(
                [
                    -sign * rng.uniform(1.0, 1.1),
                    y + rng.uniform(-0.02, 0.02),
                    z + rng.uniform(-0.01, 0.01),
                ]
            ),
            np.array(
                [
                    sign * speed * rng.uniform(0.98, 1.02),
                    sign * vy + rng.uniform(-0.03, 0.03),
                    vz + rng.uniform(-0.04, 0.04),
                ]
            ),
            sign * np.array(spin, dtype=float),
        )
    if receive:
        _, z, speed, vz, y, vy, spin = RECEIVE_FAMILIES[index // 2 % len(RECEIVE_FAMILIES)]
        return (
            np.array(
                [
                    -sign * rng.uniform(1.0, 1.16),
                    sign * (y + rng.uniform(-0.08, 0.08)),
                    z + rng.uniform(-0.035, 0.035),
                ]
            ),
            np.array(
                [
                    sign * speed * rng.uniform(0.93, 1.07),
                    sign * (vy + rng.uniform(-0.16, 0.16)),
                    vz + rng.uniform(-0.12, 0.12),
                ]
            ),
            np.array([sign, sign, 1])
            * (np.array(spin, dtype=float) * rng.uniform(0.7, 1.3) + rng.uniform(-10.0, 10.0, 3)),
        )
    _, z, speed, vz, y, vy, spin = FLIGHT_FAMILIES[index // 2 % len(FLIGHT_FAMILIES)]
    # No acceptance filtering: hard/out-of-view cases remain in the gallery.
    return (
        np.array(
            [
                -sign * rng.uniform(1.0, 1.2),
                y + rng.uniform(-0.05, 0.05),
                z + rng.uniform(-0.025, 0.025),
            ]
        ),
        np.array(
            [
                sign * speed * rng.uniform(0.95, 1.05),
                sign * vy + rng.uniform(-0.12, 0.12),
                vz + rng.uniform(-0.12, 0.12),
            ]
        ),
        sign * np.array(spin, dtype=float),
    )


def simulate(seed, index, times, *, allow_contacts=False, receive=False):
    import mujoco

    model = mujoco.MjModel.from_xml_string(scene_xml())
    data = mujoco.MjData(model)
    data.qpos[:3], data.qvel[:3], data.qvel[3:6] = launch(seed, index, receive=receive)
    aero = Aerodynamics()
    ball = model.body('ball').id
    velocity = np.zeros(6)
    positions = []
    mujoco.mj_forward(model, data)
    for t in times:
        while data.time < t - 1e-12:
            model.opt.timestep = min(
                WORLD_PROFILE.timestep_s if allow_contacts else 0.0001, t - data.time
            )
            mujoco.mj_step1(model, data)
            if data.ncon and not allow_contacts:
                raise ValueError('flight touched table/net: collision-free solver window invalid')
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, velocity, 0)
            force, torque = aero.wrench(velocity[3:], velocity[:3])
            data.xfrc_applied[ball, :3] = force
            data.xfrc_applied[ball, 3:] = torque
            mujoco.mj_step2(model, data)
        positions.append(data.qpos[:3].copy())
    return np.array(positions)


def capture_schedule(seed, index, *, end_s=0.3):
    result = []
    for i, phase in enumerate((0.0, 0.007)):
        rng = np.random.default_rng([seed, index, i + 400])
        ts = np.arange(phase, end_s + 0.000001, 1 / 30)
        ts += rng.uniform(-0.0005, 0.0005, len(ts))
        ts = ts[(ts >= 0) & (ts <= end_s)]
        result.append(ts[rng.random(len(ts)) >= 0.1])
    return result


def render_case(
    seed, index, width=640, height=480, *, capture_end_s=0.3, allow_contacts=False, receive=False
):
    times = capture_schedule(seed, index, end_s=capture_end_s)
    union = np.unique(np.r_[times[0], times[1], 0.45])
    positions = simulate(seed, index, union, allow_contacts=allow_contacts, receive=receive)
    import mujoco

    model = mujoco.MjModel.from_xml_string(scene_xml())
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    calibrations, frames, targets = [], [], []
    with mujoco.Renderer(model, height=height, width=width) as renderer:
        for i, ts in enumerate(times):
            cid = model.camera(f'sensor{i}').id
            observer = Observer(
                data.cam_xpos[cid],
                data.cam_xmat[cid].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0]),
                clock_offset_s=0.023 * i,
            )
            focal = 0.5 * height / np.tan(np.deg2rad(model.cam_fovy[cid]) / 2)
            calibrations.append(
                CameraCalibration(
                    width, height, focal, focal, (width - 1) / 2, (height - 1) / 2, observer
                )
            )
            images, truth = [], []
            for t in ts:
                p = positions[np.searchsorted(union, t)]
                data.qpos[:3] = p
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera=f'sensor{i}')
                # Sensor images have NO diagnostic paths or detected centers.
                images.append(renderer.render().copy())
                truth.append(p)
            frames.append(images)
            targets.append(truth)
    return times, calibrations, frames, targets, positions[-1]


def overview_frames(seed, index, events):
    path_times = np.linspace(0.0, 0.45, 61)
    times = np.unique(np.r_[path_times, [e['time_s'] for e in events]])
    positions = simulate(seed, index, times)
    truth_path = positions[np.searchsorted(times, path_times)]
    import mujoco

    model = mujoco.MjModel.from_xml_string(scene_xml())
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0, 0, 0.1]
    camera.distance = 4.7
    camera.azimuth = 135
    camera.elevation = -26
    result = []
    with mujoco.Renderer(model, height=480, width=800) as renderer:
        for event in events:
            data.qpos[:3] = positions[np.searchsorted(times, event['time_s'])]
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera)
            for path, color, radius in [
                (truth_path, [1, 0.8, 0.15, 1], 0.004),
                (event['solved_path_world'], [0.1, 0.95, 1, 1], 0.006),
            ]:
                for a, b in zip(path[:-1], path[1:]):
                    a, b = np.asarray(a), np.asarray(b)
                    if (
                        not np.isfinite([a, b]).all()
                        or np.max(np.abs([a, b])) > 5
                        or np.linalg.norm(a - b) < 1e-8
                    ):
                        continue
                    scene = renderer.scene
                    geom = scene.geoms[scene.ngeom]
                    scene.ngeom += 1
                    mujoco.mjv_initGeom(
                        geom,
                        mujoco.mjtGeom.mjGEOM_CAPSULE,
                        np.zeros(3),
                        np.zeros(3),
                        np.eye(3).ravel(),
                        np.array(color, dtype=np.float32),
                    )
                    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, radius, a, b)
            result.append(renderer.render().copy())
    return result, truth_path.tolist()
