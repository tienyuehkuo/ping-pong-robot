"""Native rendered kinematic mechanism gallery; no ball contact/dynamics claims."""

from dataclasses import asdict
import numpy as np
import mujoco as m
from ping_pong_sim.simulation.arm_concepts import CONCEPTS, DURATION_S, pose, tool_target
from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z
from ping_pong_sim.simulation.table_scene import scene_xml
from ping_pong_sim.demos.rgb_demo import png

VIEWS = ('oblique', 'side', 'top')
SCOPE = (
    'Prescribed kinematic concept animations in the regulation-table frame. '
    'Not an actuated dynamics simulation, collision certification, camera-driven '
    'controller, real-time throughput benchmark or ball-contact demonstration. '
    'No ball state or playing controller is used. Motion speed is illustrative; '
    'changing playback speed does not establish motor capability.'
)


def _add(scene, kind, size, position, rotation, color):
    if scene.ngeom >= scene.maxgeom:
        raise ValueError('native scene capacity exceeded')
    geom = scene.geoms[scene.ngeom]
    m.mjv_initGeom(
        geom,
        kind,
        np.asarray(size, dtype=float),
        np.asarray(position, dtype=float),
        np.asarray(rotation, dtype=float).ravel(),
        np.asarray(color, dtype=np.float32),
    )
    geom.category = m.mjtCatBit.mjCAT_DECOR
    scene.ngeom += 1
    return geom


def _add_mesh(scene, model, part):
    """MuJoCo recentres meshes when loading them, so undo that shift when placing one."""
    mesh = model.mesh(part['mesh']).id
    recentred = np.empty(9)
    m.mju_quat2Mat(recentred, model.mesh_quat[mesh])
    rotation = np.asarray(part['rotation'])
    geom = _add(
        scene,
        m.mjtGeom.mjGEOM_MESH,
        np.ones(3),
        part['position'] + rotation @ model.mesh_pos[mesh],
        rotation @ recentred.reshape(3, 3),
        part['color'],
    )
    geom.dataid = 2 * mesh


def add_parts(scene, parts, model=None):
    """Draw decorative parts; mesh parts need the model that holds their assets."""
    for part in parts:
        kind = part['kind']
        color = part['color']
        if kind == 'mesh':
            _add_mesh(scene, model, part)
        elif kind == 'link':
            a, b = np.asarray(part['a']), np.asarray(part['b'])
            d = b - a
            length = np.linalg.norm(d)
            rotation = np.empty((3, 3))
            m.mju_quat2Mat(rotation.ravel(), _quat_from_z(d / length))
            _add(
                scene,
                m.mjtGeom.mjGEOM_CAPSULE,
                [part['radius'], length / 2, 0.0],
                (a + b) / 2,
                rotation,
                color,
            )
        elif kind == 'sphere':
            _add(
                scene,
                m.mjtGeom.mjGEOM_SPHERE,
                [part['radius']] * 3,
                part['position'],
                np.eye(3),
                color,
            )
        elif kind == 'box':
            _add(scene, m.mjtGeom.mjGEOM_BOX, part['size'], part['position'], np.eye(3), color)
        elif kind == 'racket':
            rotation = np.empty((3, 3))
            m.mju_quat2Mat(rotation.ravel(), _quat_from_z(part['normal']))
            _add(
                scene,
                m.mjtGeom.mjGEOM_CYLINDER,
                [part['radius'], part['half_thickness'], 0.0],
                part['position'],
                rotation,
                color,
            )


def make_batch(config):
    view = config.get('arm_view', 'oblique')
    if view not in VIEWS:
        raise ValueError('arm_view must be oblique, side or top')
    times = np.linspace(0.0, DURATION_S, 73)
    model = m.MjModel.from_xml_string(scene_xml())
    data = m.MjData(model)
    # Viewing context only: hide the unplayed ball, leaving table/net unchanged.
    data.qpos[:3] = [0, 0, -10]
    m.mj_forward(model, data)
    camera = m.MjvCamera()
    camera.lookat[:] = [1.05, 0, 0.35]
    camera.distance = 4.25
    camera.azimuth, camera.elevation = {
        'oblique': (120, -25),
        'side': (90, -8),
        'top': (90, -89.5),
    }[view]
    assets = {}
    designs = []
    path = [tool_target(float(t))[0] for t in times]
    with m.Renderer(model, height=320, width=480, max_geom=1000) as renderer:
        for design_index, concept in enumerate(CONCEPTS):
            states = [pose(concept.id, float(t)) for t in times]
            for i, state in enumerate(states):
                renderer.update_scene(data, camera=camera)
                add_parts(renderer.scene, state['parts'])
                for j in range(0, len(path) - 1, 3):
                    add_parts(
                        renderer.scene,
                        [
                            dict(
                                kind='link',
                                a=path[j],
                                b=path[min(j + 3, len(path) - 1)],
                                radius=0.004,
                                color=[1.0, 0.85, 0.2, 0.65],
                            )
                        ],
                    )
                assets[(design_index, i, False)] = png(renderer.render().copy())
            samples = [{k: v for k, v in state.items() if k != 'parts'} for state in states]
            designs.append(
                dict(
                    asdict(concept),
                    frames=list(range(len(times))),
                    samples=samples,
                    max_link_closure_error_m=max(s['max_link_closure_error_m'] for s in states),
                )
            )
    return dict(
        duration_s=DURATION_S,
        fps=12,
        times_s=times.tolist(),
        designs=designs,
        validation_scope=SCOPE,
        camera=view,
        legend=dict(
            red='racket',
            blue='driven/proximal structure',
            teal='distal/sliding structure',
            orange='joints/platform or tension cables',
            yellow='illustrative common racket-centre path',
        ),
        motion=dict(
            phases=['prepare', 'strike', 'follow-through', 'recover'],
            reference='Common illustrative task-space path, not tuned to ensure ball contact',
            limits='Joint speeds, acceleration, torque, tension, collisions and singularity clearance are unvalidated',
        ),
    ), assets
