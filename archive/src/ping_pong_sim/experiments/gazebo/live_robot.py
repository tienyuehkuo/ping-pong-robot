"""Run one camera-only controller live against a Gazebo table.

Pictures and the table's clock come in; racket commands go out. The true ball path
arrives after the game has ended and is used only for scoring.
"""

from collections import deque
from contextlib import contextmanager
import gc
import threading
from time import perf_counter

import numpy as np

from ping_pong_sim.control.real_time_return import RealTimeLoop, RealTimeReturnPeer
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.experiments.gazebo.belief_feed import BeliefFeed
from ping_pong_sim.experiments.gazebo.table_client import picture_array

# The table sends its time every 4 ms, so a longer silence means that it has stopped.
LISTENER_STOP_S = 1.0
STAGES = ('detection', 'estimation', 'planning')


class TableClock:
    """The table's time, read from its messages and carried forward between them.

    The least delayed recent message gives the best reading. Old ones are dropped
    because the table's clock may run slightly slower than this computer's.
    """

    def __init__(self, keep=50, now=perf_counter):
        self.offsets, self.now = deque(maxlen=keep), now
        self.offset = None

    def update(self, table_s):
        self.offsets.append(self.now() - table_s)
        self.offset = min(self.offsets)

    def __call__(self):
        return 0.0 if self.offset is None else max(0.0, self.now() - self.offset)


def racket_command(kind, command):
    """What a racket needs to know: where, when and how to meet the ball."""
    if kind == 'cancel_preparation':
        return dict(kind=kind)
    plan = command['update']['result']['return_plan']
    keys = ('contact_position', 'normal', 'surface_velocity')
    hit_time_s = command['origin_s'] + plan['deadline_s']
    return dict(kind=kind, plan=dict({key: plan[key] for key in keys}, hit_time_s=hit_time_s))


@contextmanager
def no_garbage_pauses():
    """Put off Python's garbage collection, which can stop a long game for many milliseconds."""
    gc.collect()
    gc.disable()
    try:
        yield
    finally:
        gc.enable()


def play_live(table, side, cameras, *, seed, case, until_s, pin_workers=True, viewer=None):
    """Return what the controller did, then the table's record of what happened.

    `viewer` names a host that may show this controller's beliefs while it plays.
    """
    clock = TableClock()
    loop = RealTimeLoop(clock)
    swings, picture_delay_s = [], []
    beliefs = None if viewer is None else BeliefFeed(side, cameras, viewer)

    def move_racket(command):
        table.link.send(command)
        if beliefs is not None:
            beliefs.racket(command, loop.clock())

    def swing(command):
        planned = racket_command('swing', command)
        move_racket(planned)
        cutoff_s = command['origin_s'] + command['cutoff_s']
        swings.append(
            dict(
                planned['plan'],
                command_late_s=loop.clock() - cutoff_s,
                target=peer.active['target'],
            )
        )

    def prepare(command):
        kind = 'prepare' if command['kind'] == 'prepare' else 'cancel_preparation'
        move_racket(racket_command(kind, command))

    config = TimingConfig(surfaces='gazebo')
    peer = RealTimeReturnPeer(
        side,
        cameras,
        config,
        loop,
        swing,
        seed=seed,
        case=case,
        preparation_sink=prepare,
        pin_workers=pin_workers,
        on_update=None if beliefs is None else lambda peer: beliefs.update(peer, loop.clock()),
    )

    def deliver(record, payload):
        now = loop.clock()
        picture_delay_s.append(now - record['time_s'])
        name = f'{record["camera"]}:{len(picture_delay_s)}'
        picture = picture_array(record, payload)
        peer.capture(
            dict(id=name, camera=record['camera'], capture_s=record['time_s'], payload=picture),
            now,
        )

    finished = threading.Event()

    def fail(error):
        raise error

    def listen():
        try:
            while not finished.is_set():
                record, payload = table.receive()
                if record['kind'] == 'clock':
                    clock.update(record['time_s'])
                else:
                    loop.call(lambda record=record, payload=payload: deliver(record, payload))
        except Exception as error:
            # Without the table its clock stands still, so the loop would never end.
            loop.call(lambda error=error: fail(error))

    listener = threading.Thread(target=listen, daemon=True)
    try:
        listener.start()
        with no_garbage_pauses():
            table.serve()
            loop.run(until_s)
    finally:
        finished.set()
        listener.join(LISTENER_STOP_S)
        if listener.is_alive():
            table.close()
            listener.join()
        peer.lanes.stop()
        if beliefs is not None:
            beliefs.finish(min(until_s, loop.clock()))
    truth = table.finish()
    return dict(
        side=side,
        seed=seed,
        case=case,
        swings=swings,
        balls=[
            dict(
                noticed_s=leg['incoming_detection']['available_s'],
                target=leg['target'],
                swung=leg['commitment'] is not None,
                closed=leg.get('closed_reason'),
                problems=[
                    [round(entry['available_s'], 3), entry['result']['error']]
                    for entry in leg['estimates'] + leg['updates']
                    if entry['result'].get('error')
                ],
            )
            for leg in peer.legs
        ],
        pictures=len(picture_delay_s),
        pictures_processed=len(peer.observations),
        picture_delay_s=picture_delay_s,
        calculation_s={
            stage: [t['end_s'] - t['start_s'] for t in peer.trace if t['stage'] == stage]
            for stage in STAGES
        },
        truth=truth,
    )


def spread_ms(values):
    if not values:
        return None
    return {
        name: round(1000 * float(np.quantile(values, q)), 1)
        for name, q in (('median', 0.5), ('p99', 0.99), ('max', 1.0))
    }


def controller_summary(runs):
    """How quickly the controllers worked, over all their games."""
    return dict(
        pictures=sum(run['pictures'] for run in runs),
        pictures_processed=sum(run['pictures_processed'] for run in runs),
        picture_delay_ms=spread_ms([d for run in runs for d in run['picture_delay_s']]),
        command_late_ms=spread_ms([s['command_late_s'] for run in runs for s in run['swings']]),
        calculation_ms={
            stage: spread_ms([d for run in runs for d in run['calculation_s'][stage]])
            for stage in STAGES
        },
    )
