"""Compatibility shim; implementation lives in ping_pong_sim.demos."""
import sys as _sys
from .demos import rgb_table_scene as _implementation
if __name__ == "__main__":
    _implementation.main()
else:
    _sys.modules[__name__] = _implementation
