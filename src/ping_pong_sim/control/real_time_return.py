"""Run one camera-only controller against a real clock instead of a modeled one.

Pictures arrive at their recorded delivery times. Ball detection runs here;
estimation and planning each run in their own process, as they would beside a
robot. Nothing waits for a slow calculation: a late swing is late.
"""

import heapq
from queue import Empty, SimpleQueue
from time import perf_counter

from ping_pong_sim.control.autonomous_return import AutonomousReturnPeer
from ping_pong_sim.control.controller_callbacks import controller_callbacks
from ping_pong_sim.control.process_lanes import ProcessCallback, ProcessLanes
from ping_pong_sim.scenarios.return_targets import scenario_target

LANE_CALLBACKS = dict(estimation='solve', planning='plan')


def leg_callbacks(cameras, config, seed, case, side):
    """Keep each flight's calculation state inside the worker that owns it."""
    legs = {}

    def run(name, job):
        turn, value = job
        if turn not in legs:
            target = scenario_target(seed, case + 2 * turn, side)
            legs[turn] = controller_callbacks(cameras, config, True, target)
        return legs[turn][name](value)

    return {name: lambda job, name=name: run(name, job) for name in LANE_CALLBACKS.values()}


class RealTimeLoop:
    """Fire timed events and finished calculations in one thread, on the wall clock.

    `clock` replaces the wall clock when the table has its own, slightly different one.
    """

    def __init__(self, clock=None):
        self.shared_clock = clock
        self.events, self.finished = [], SimpleQueue()
        self.serial = 0
        self.started = None
        self.lateness_s = []

    def clock(self):
        if self.shared_clock is not None:
            return self.shared_clock()
        return 0.0 if self.started is None else perf_counter() - self.started

    def post(self, when, priority, callback):
        self.serial += 1
        heapq.heappush(self.events, (when, priority, self.serial, callback))

    def when_done(self, future, callback):
        future.add_done_callback(lambda done: self.call(lambda: callback(done.result())))

    def call(self, callback):
        """Run `callback` in the loop's thread soon. Any thread may ask."""
        self.finished.put(callback)

    def run(self, until_s):
        """Handle everything due by `until_s`, then stop without waiting for other work."""
        self.started = perf_counter()
        while True:
            now = self.clock()
            due = bool(self.events) and self.events[0][0] <= min(now, until_s)
            if not due and now >= until_s:
                return
            next_event = self.events[0][0] if self.events else until_s
            wait = 0.0 if due else max(0.0, min(next_event, until_s) - now)
            try:
                callback = self.finished.get(timeout=wait) if wait else self.finished.get(False)
            except Empty:
                if due:
                    when, _, _, callback = heapq.heappop(self.events)
                    self.lateness_s.append(self.clock() - when)
                    callback()
            else:
                callback()


class RealTimeReturnPeer(AutonomousReturnPeer):
    """The same controller decisions, with calculations taking the time they really take."""

    def __init__(
        self,
        side,
        cameras,
        config,
        loop,
        command_sink,
        *,
        seed,
        case,
        preparation_sink=lambda command: None,
        pin_workers=True,
        on_update=None,
    ):
        super().__init__(
            side,
            cameras,
            config,
            loop.post,
            command_sink,
            seed=seed,
            case=case,
            preparation_sink=preparation_sink,
        )
        self.loop = loop
        self.on_update = on_update
        self.check_s = []
        args = (cameras, self.config, seed, case, side)
        self.lanes = ProcessLanes(
            {
                stage: ProcessCallback(leg_callbacks, args, name)
                for stage, name in LANE_CALLBACKS.items()
            },
            pin=pin_workers,
        )

    def _deliver(self, capture, now):
        super()._deliver(capture, max(now, self.loop.clock()))

    def _estimate_next(self, now):
        # The controller comes here after every detection and every estimate.
        super()._estimate_next(now)
        if self.on_update is not None:
            self.on_update(self)

    def _schedule(self, stage, now, cost, action, detail):
        # Detection already ran on the real clock, so its cost has passed.
        end = self.loop.clock()
        super()._schedule(stage, now, max(0.0, end - now), action, detail)

    def _check(self, leg, now):
        began = self.loop.clock()
        super()._check(leg, now)
        self.check_s.append(self.loop.clock() - began)

    def _calculate(self, stage, leg, value, now, finish, detail):
        self.busy[stage] = True

        def completed(outcome):
            result, _, _ = outcome
            end = self.loop.clock()
            self.trace.append(dict(stage=stage, start_s=now, end_s=end, **detail))
            finish(None if result is None else result[0], end - now, end)

        future = self.lanes.submit(stage, (leg['turn'], value), 0.0)
        self.loop.when_done(future, completed)
