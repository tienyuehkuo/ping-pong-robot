"""Persistent spawn-safe controller lanes with process-local numerical limits."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
import multiprocessing
import os
import time


@dataclass(frozen=True)
class ProcessCallback:
    factory: object
    args: tuple
    name: str

    def __call__(self, value):
        raise RuntimeError('ProcessCallback requires its persistent worker')


_callback = None
_limits = None
_worker_info = None


def _initialize(spec, cpu):
    global _callback, _limits, _worker_info
    from threadpoolctl import threadpool_limits, threadpool_info

    affinity = None
    if cpu is not None:
        os.sched_setaffinity(0, {cpu})
        affinity = sorted(os.sched_getaffinity(0))
    _callback = spec.factory(*spec.args)[spec.name]
    # Factory imports numerical dependencies before process-local caps apply.
    # Parent environment and thread pools remain untouched.
    _limits = threadpool_limits(limits=1)
    _worker_info = dict(
        pid=os.getpid(), cpu_affinity=affinity, native_thread_limit=1, threadpools=threadpool_info()
    )


def _probe():
    return _worker_info


def _invoke(value, epoch):
    start = time.perf_counter() - epoch
    result = _callback(value)
    return result, start, time.perf_counter() - epoch


class ProcessLanes:
    """One initialized process/lane; scheduler submits at most one job/lane.

    Turn `pin` off when other lanes share these CPUs, or they would all pick the same ones.
    """

    def __init__(self, specs, *, pin=True):
        self.pools = {}
        self.workers = {}
        cpus = sorted(os.sched_getaffinity(0)) if hasattr(os, 'sched_getaffinity') else []
        # Leave at least one allowed CPU outside lane affinity for scheduler/OS.
        assign = cpus if pin and len(cpus) >= len(specs) + 1 else []
        started = time.perf_counter()
        try:
            for index, (stage, spec) in enumerate(specs.items()):
                cpu = assign[index] if assign else None
                self.pools[stage] = ProcessPoolExecutor(
                    max_workers=1,
                    mp_context=multiprocessing.get_context('spawn'),
                    initializer=_initialize,
                    initargs=(spec, cpu),
                )
            probes = {stage: pool.submit(_probe) for stage, pool in self.pools.items()}
            for stage, future in probes.items():
                self.workers[stage] = future.result(timeout=60)
        except BaseException:
            self.shutdown()
            raise
        self.metadata = dict(
            workers=self.workers,
            startup_wall_s=time.perf_counter() - started,
            startup_before_replay=True,
            affinity_policy='disjoint lane CPUs; not exclusive host reservation'
            if assign
            else 'OS scheduled; not requested, insufficient allowed CPUs or affinity unavailable',
            available_cpu_count=len(cpus) if cpus else os.cpu_count(),
            native_thread_limit=1,
            reservation='No hard real-time or cgroup CPU-bandwidth guarantee',
        )

    def submit(self, stage, value, epoch):
        return self.pools[stage].submit(_invoke, value, epoch)

    def shutdown(self):
        for pool in self.pools.values():
            pool.shutdown(wait=True, cancel_futures=True)

    def stop(self, timeout_s=1.0):
        """End the workers now, abandoning any calculation that is still running."""
        # Python 3.11 has no public way to end a pool's workers. They are ours alone.
        workers = [w for pool in self.pools.values() for w in (pool._processes or {}).values()]
        for worker in workers:
            worker.terminate()
        for pool in self.pools.values():
            pool.shutdown(wait=False, cancel_futures=True)
        deadline = time.perf_counter() + timeout_s
        for worker in workers:
            worker.join(max(0.0, deadline - time.perf_counter()))
            if worker.is_alive():
                worker.kill()
