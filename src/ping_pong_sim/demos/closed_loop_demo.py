"""Camera-derived physical return with virtual real-time latency accounting."""

import argparse
from concurrent.futures import Future
from threading import Lock
from dataclasses import asdict
from http.server import ThreadingHTTPServer
from time import perf_counter
import numpy as np
from ping_pong_sim.demos.timing_demo import Demo as TimingDemo, make_batch
from ping_pong_sim.demos.rgb_demo import handler
from ping_pong_sim.simulation.table_scene import flight_info, receive_gallery
from ping_pong_sim.simulation.return_execution import execute_return
from ping_pong_sim.control.return_policy import eligible_return_updates
from ping_pong_sim.planning.return_planning import ReturnTarget
from ping_pong_sim.control.timing_config import TimingConfig, timing_query_values
from ping_pong_sim.demos.closed_loop_render import render_execution
from ping_pong_sim.demos.return_targets import query_target
from ping_pong_sim.scenarios.return_targets import scenario_target, TARGET_GALLERY_VERSION


class Demo(TimingDemo):
    def __init__(self):
        super().__init__()
        self._generation_lock = Lock()
        self._pending = {}

    def generate(self, seed, case, mode, config, target=None):
        target = target or scenario_target(seed, case, config.receiving_side)
        # Coalesce only overlapping identical requests (e.g. browser reload).
        # A later explicit Generate still performs a fresh measured run.
        key = (seed, case, mode, config, target)
        with self.lock:
            pending = self._pending.get(key)
            owner = pending is None
            if owner:
                pending = Future()
                self._pending[key] = pending
        if not owner:
            return pending.result()
        try:
            # Keep native rendering serialized, but do not hold the asset lock
            # during expensive computation or make duplicate requests queue runs.
            with self._generation_lock:
                batch, assets = make_batch(seed, case, mode, config, physical=True, target=target)
                with self.lock:
                    self.revision += 1
                    batch['revision'] = self.revision
                    self.batch, self.assets = batch, assets
            pending.set_result(batch)
            return batch
        except BaseException as exc:
            pending.set_exception(exc)
            raise
        finally:
            with self.lock:
                self._pending.pop(key, None)


def generate_query(demo, query):
    values = timing_query_values(query, physical=True)
    seed = int(query.get('seed', ['20261207'])[0])
    case = int(query.get('case', ['0'])[0])
    config = TimingConfig(**values)
    target_mode, target = query_target(query, seed, case, config)
    batch = demo.generate(seed, case, query.get('mode', ['clean'])[0], config, target)
    if isinstance(batch, dict):
        batch['target_mode'] = target_mode
        batch['target_gallery_version'] = (
            TARGET_GALLERY_VERSION if target_mode == 'varied' else None
        )
    return batch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = ThreadingHTTPServer(
        (args.host, args.port), handler(Demo(), 'closed_loop_demo.html', generate_query)
    )
    print(f'Closed-loop camera return http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
