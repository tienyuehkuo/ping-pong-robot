"""Compatibility shim; implementation lives in ping_pong_sim.demos."""
import sys as _sys
from .demos import calibrated_comparison as _implementation
if __name__ == "__main__":
    _implementation.main()
else:
    _sys.modules[__name__] = _implementation
