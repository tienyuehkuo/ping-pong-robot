"""Fixed-rate projected gradient descent; no line search or momentum."""
from __future__ import annotations

import numpy as np
from scipy.optimize import OptimizeResult


def project_shot_parameters(x):
    """Euclidean projection in the solver's normalized coordinates.

    Velocity and spin each lie in a unit ball; elapsed time lies in [0, 1].
    The input is never mutated.
    """
    result = np.array(x, dtype=float, copy=True)
    for group in (slice(0, 3), slice(3, 6)):
        largest = float(np.max(np.abs(result[group])))
        if largest > 0. and np.isfinite(largest):
            unit = result[group] / largest
            scaled_norm = float(np.linalg.norm(unit))
            if largest > 1. / scaled_norm:
                result[group] = unit / scaled_norm
    result[6] = np.clip(result[6], 0., 1.)
    return result


def minimize_projected(fun, jac, x0, *, learning_rate, max_iterations,
                       tolerance, callback=None):
    """One new coarse evaluation per nonstationary update, plus verification.

    Derivatives use the current point's retained forward record. The shared
    objective owns budgets, verification and best-candidate selection. A small
    projected gradient is a stationarity test, not proof the target was met.
    """
    x = project_shot_parameters(x0)
    value = fun(x)
    updates = 0
    success, status, message = False, 9, 'Iteration limit reached'
    for _ in range(max_iterations):
        gradient = jac(x)
        proposal = project_shot_parameters(x - learning_rate * gradient)
        if not np.isfinite(proposal).all():
            status, message = 2, 'Nonfinite projected update'
            break
        if np.linalg.norm(proposal - x) / learning_rate <= tolerance:
            success, status, message = True, 0, 'Projected gradient tolerance reached'
            break
        x = proposal
        value = fun(x)
        updates += 1
        if callback is not None:
            callback(x)
    return OptimizeResult(x=x, fun=value, nit=updates, success=success,
                          status=status, message=message)
