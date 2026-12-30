"""Deterministic serves and other launches of the ball. Needs only NumPy."""

import numpy as np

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
