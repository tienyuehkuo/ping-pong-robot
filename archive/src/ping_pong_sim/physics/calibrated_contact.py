"""Controller-owned partial-slip impulse map; no world/simulator dependencies.

An effective three-parameter response identified from measured contacts, not
universal material constants. Surface point motion is frozen during contact.
"""

from dataclasses import dataclass
import math
import numpy as np
from ping_pong_sim.physics.surface_contact import (
    BallProperties,
    ContactLaw,
    ContactResult,
    SurfaceContact,
    predict_contact,
)


@dataclass(frozen=True)
class CalibratedContactLaw:
    restitution: float
    friction: float
    slip_removal: float

    def __post_init__(self):
        ContactLaw(self.restitution, self.friction)
        if not math.isfinite(self.slip_removal) or not 0 <= self.slip_removal <= 1:
            raise ValueError('slip_removal must be finite and in [0, 1]')


def predict_calibrated_contact(
    velocity,
    spin,
    surface: SurfaceContact,
    law: CalibratedContactLaw,
    ball: BallProperties = BallProperties(),
):
    # Reuse baseline validation, normal response and immutable result contract.
    baseline = predict_contact(velocity, spin, surface, ContactLaw(law.restitution, 0.0), ball)
    if baseline.regime == 'no_impact':
        return baseline
    s = baseline.slip_before
    speed = float(np.linalg.norm(s))
    stop = speed / (1 / ball.mass + ball.radius**2 / ball.inertia)
    desired = law.slip_removal * stop
    available = law.friction * baseline.normal_impulse
    magnitude = min(desired, available)
    tangent = -magnitude * s / speed if speed else np.zeros(3)
    impulse = baseline.normal_impulse * surface.normal + tangent
    v = np.asarray(velocity, dtype=float)
    w = np.asarray(spin, dtype=float)
    r = -ball.radius * surface.normal
    angular = np.cross(r, impulse)
    out_v = v + impulse / ball.mass
    out_w = w + angular / ball.inertia
    contact = out_v - surface.point_velocity + np.cross(out_w, r)
    slip = contact - np.dot(contact, surface.normal) * surface.normal
    delta = float(
        np.dot(v, impulse)
        + np.dot(impulse, impulse) / (2 * ball.mass)
        + np.dot(w, angular)
        + np.dot(angular, angular) / (2 * ball.inertia)
    )
    regime = (
        'sticking'
        if speed == 0
        else 'sliding'
        if available < desired
        else 'sliding_to_sticking'
        if law.slip_removal == 1
        else 'partial_slip'
    )
    return ContactResult(
        out_v,
        out_w,
        impulse,
        baseline.normal_impulse,
        tangent,
        surface.point_velocity,
        baseline.normal_velocity_before,
        baseline.normal_velocity_after,
        s,
        slip,
        regime,
        delta,
        delta - float(np.dot(surface.point_velocity, impulse)),
    )


def fit_contact_law(records, velocity_scale=0.2):
    """Fit only supplied calibration records using bounded robust least squares.

    Input rows: velocity/spin/normal/surface_velocity and actual_velocity.
    Incoming states are treated as measured; their uncertainty needs a separate
    sensitivity study. Weak friction identification is reported via Jacobian rank.
    """
    from scipy.optimize import least_squares

    if not records or not math.isfinite(velocity_scale) or velocity_scale <= 0:
        raise ValueError('nonempty calibration records and positive scale required')
    prepared = [
        (r, SurfaceContact(normal=r['normal'], velocity=r['surface_velocity'])) for r in records
    ]

    def residual(x):
        law = CalibratedContactLaw(*x)
        return np.concatenate(
            [
                (
                    predict_calibrated_contact(r['velocity'], r['spin'], s, law).velocity
                    - np.asarray(r['actual_velocity'])
                )
                / velocity_scale
                for r, s in prepared
            ]
        )

    fits = [
        least_squares(
            residual,
            [e, mu, beta],
            bounds=([0, 0, 0], [1, 3, 1]),
            loss='huber',
            max_nfev=200,
            diff_step=1e-5,
        )
        for e, mu, beta in ((0.8, 0.3, 0.25), (0.9, 0.05, 0.5), (0.7, 0.8, 0.8))
    ]
    best = min(fits, key=lambda x: x.cost)
    singular = np.linalg.svd(best.jac, compute_uv=False)
    return CalibratedContactLaw(*best.x), dict(
        success=bool(best.success),
        cost=float(best.cost),
        evaluations=int(best.nfev),
        jacobian_singular_values=singular.tolist(),
        jacobian_rank=int(np.linalg.matrix_rank(best.jac)),
        note='Friction above saturation onset may be only lower-bounded; rank alone is local.',
    )


def predict_controller_contact(velocity, spin, surface, law, ball=BallProperties()):
    """Explicit law-based controller dispatch; baseline remains the default."""
    if isinstance(law, CalibratedContactLaw):
        return predict_calibrated_contact(velocity, spin, surface, law, ball)
    return predict_contact(velocity, spin, surface, law, ball)
