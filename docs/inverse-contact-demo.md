# Inverse racket-contact demo

Start with `python -m ping_pong_sim.inverse_contact_demo --host 0.0.0.0 --port 8765`, then open port 8765 in a browser. Default binding is loopback. In Docker, expose the chosen port and set DISPLAY/Xvfb or provide an EGL/OSMesa-capable MuJoCo renderer; the container command and graphics setup have not been validated here.

Use **Apply scales / Re-solve** to change priorities without changing the seed, incoming state or requested target. **New seed** generates a separate case.

The page offers seeded **reachable** and **arbitrary independent target** cases, four editable positive objective scales, pause/resume, replay, scrubbing, camera views, and a new-seed control. Reachable mode forward-generates target outcomes from a hidden witness, then invokes inverse search using only incident velocity/spin and the target; arbitrary mode samples the target independently. Incompatible targets remain intact and use the solver's weighted best-effort result rather than target substitution.

The visual scene and frames are rendered through MuJoCo's native renderer. The displayed trajectories and ball spin are analytical replay: an instantaneous generic contact map followed by gravity-only flight. This is **not** an independently simulated racket collision, force history, or arm feasibility result. The racket disk is rendered at the candidate normal and translated at its local point velocity; angular racket motion is not inferred. Target path is magenta, incoming is cyan, achieved outgoing is orange.

Install the project dependencies (including MuJoCo and Pillow), then run `pytest tests/test_inverse_contact_demo.py`. A native render additionally requires MuJoCo's supported graphics backend. The implementation makes no claim that the Docker graphics entry command has been exercised.
