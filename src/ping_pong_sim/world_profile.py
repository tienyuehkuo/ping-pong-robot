"""Shared numerical world contract and independent contact experiment.

Provisional simulation profile, not measured material calibration. Experiments
are evaluation instrumentation, never controller input.
"""

from dataclasses import asdict, dataclass
import math
import numpy as np
from .ball_physics import CONTACT_SOLREF, CONTACT_SOLIMP, TIMESTEP, RADIUS


@dataclass(frozen=True)
class WorldProfile:
    id: str = 'table-world-v1'
    solref: str = CONTACT_SOLREF
    solimp: str = CONTACT_SOLIMP
    friction: str = '.3 .3 .005 .0001 .0001'
    timestep_s: float = TIMESTEP
    table_length_m: float = 2.74
    table_width_m: float = 1.525
    table_surface_z_m: float = 0.0
    net_height_m: float = 0.1525

    @property
    def reference_restitution(self):
        stiffness, damping = -np.fromstring(self.solref, sep=' ')
        zeta = damping / (2 * math.sqrt(stiffness))
        return math.exp(-math.pi * zeta / math.sqrt(1 - zeta * zeta))

    def metadata(self):
        return dict(
            asdict(self),
            reference_restitution=self.reference_restitution,
            validation='Provisional numerical contact; not experimentally calibrated',
            frame='SI, table surface z=0; +z up',
            contact_model='MuJoCo compliant contact, not analytical impact',
        )

    def table_pair(self, ball='ball', table='table'):
        return (
            f'<pair name="ball_table" geom1="{ball}" geom2="{table}" condim="3" '
            f'friction="{self.friction}" solref="{self.solref}" solimp="{self.solimp}"/>'
        )


WORLD_PROFILE = WorldProfile()


def contact_experiment(
    *, velocity=(0.0, 0.0, 0.0), spin=(0.0, 0.0, 0.0), height_m=0.3, duration_s=0.65, dt=TIMESTEP
):
    """Drop/oblique impact in exact production RGB scene; no hit-state reset.

    Aero disabled to isolate contact. Spin is body-frame at identity launch;
    measured angular velocity is world-frame. Truth is evaluator-only.
    """
    import mujoco as m
    from .demos.rgb_table_scene import scene_xml

    v, w = np.asarray(velocity, dtype=float), np.asarray(spin, dtype=float)
    if v.shape != (3,) or w.shape != (3,) or not np.isfinite([v, w]).all():
        raise ValueError('velocity/spin must be finite 3-vectors')
    if not (
        math.isfinite(dt)
        and 0 < dt <= TIMESTEP
        and math.isfinite(height_m)
        and RADIUS < height_m <= 2
        and math.isfinite(duration_s)
        and 0.05 <= duration_s <= 2
    ):
        raise ValueError('invalid contact experiment bounds')
    model = m.MjModel.from_xml_string(scene_xml())
    model.opt.timestep = dt
    data = m.MjData(model)
    data.qpos[:3] = [0.55, 0.0, height_m]
    data.qvel[:3], data.qvel[3:6] = v, w
    ball, table = model.geom('ball').id, model.geom('table').id
    body = model.body('ball').id
    samples, before, after, onset = [], None, None, None
    was = False
    velocity6 = np.zeros(6)
    nsteps = int(math.ceil(duration_s / dt))
    stride = max(1, int(round(0.005 / dt)))
    previous = data.qvel[:3].copy()
    for i in range(nsteps + 1):
        m.mj_forward(model, data)
        touching = any({int(c.geom1), int(c.geom2)} == {ball, table} for c in data.contact)
        if touching and not was and onset is None:
            onset, before = float(data.time), previous.copy()
        if was and not touching and after is None:
            m.mj_objectVelocity(model, data, m.mjtObj.mjOBJ_BODY, body, velocity6, 0)
            after = dict(
                time_s=float(data.time),
                velocity=data.qvel[:3].tolist(),
                spin_world=velocity6[:3].tolist(),
            )
        if i % stride == 0 or i == nsteps:
            samples.append(
                dict(
                    time_s=float(data.time),
                    position=data.qpos[:3].tolist(),
                    quaternion=data.qpos[3:7].tolist(),
                )
            )
        previous, was = data.qvel[:3].copy(), touching
        if i < nsteps:
            m.mj_step(model, data)
    restitution = None if after is None or before is None else after['velocity'][2] / (-before[2])
    predictor = None
    if before is not None and after is not None:
        from .surface_contact import predict_contact, ContactLaw, SurfaceContact

        predicted = predict_contact(
            before, w, SurfaceContact(), ContactLaw(WORLD_PROFILE.reference_restitution, 0.3)
        )
        predictor = dict(
            velocity=predicted.velocity.tolist(),
            spin=predicted.spin.tolist(),
            velocity_error_m_s=float(np.linalg.norm(predicted.velocity - after['velocity'])),
            note='Rigid instantaneous approximation; spring-damper reference is not fitted to this run',
        )
    return dict(
        experiment='table-contact',
        world_profile=WORLD_PROFILE.metadata(),
        settings=dict(
            velocity=v.tolist(),
            spin=w.tolist(),
            height_m=height_m,
            duration_s=duration_s,
            dt=dt,
            aerodynamics=False,
        ),
        samples=samples,
        contact_time_s=onset,
        incoming_velocity=None if before is None else before.tolist(),
        outgoing=after,
        measured_restitution=restitution,
        analytical_comparison=predictor,
        note='Production-scene evaluation; no controller or per-shot fitting',
    )
