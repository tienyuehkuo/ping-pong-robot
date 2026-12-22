"""Frozen native racket-contact material; never adjusted per shot."""

import math

STIFFNESS = 1e8


DAMPING = 1000.0


ZETA = DAMPING / (2 * math.sqrt(STIFFNESS))


REFERENCE_E = math.exp(-math.pi * ZETA / math.sqrt(1 - ZETA**2))
