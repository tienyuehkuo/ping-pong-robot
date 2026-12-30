"""Play one ball in Gazebo for one or two controllers in another container.

Gazebo's own physics handles gravity and every contact. This add-on supplies the
air force, launches the ball and moves the rackets as commanded.

Each controller has its own connection. It receives the time and the pictures of its
own two cameras, and sends commands for its own racket. The true ball path is sent
only after every controller has said that it is finished.
"""

import argparse
from bisect import bisect_left
from contextlib import suppress
import gc
import math
import os
from queue import SimpleQueue
import select
import socket
import sys
import tempfile
import threading
import time

import numpy as np

from ping_pong_sim.physics.ball_physics import RADIUS, Aerodynamics
from ping_pong_sim.simulation.gazebo_arm import ArmRacket, arm_sdf
from ping_pong_sim.simulation.gazebo_rackets import STEP_S, CommandedRacket, find_link
from ping_pong_sim.simulation.gazebo_world import SIDE_CAMERAS, camera_topic, world_sdf
from ping_pong_sim.simulation.message_link import MessageLink
from ping_pong_sim.simulation.picture_feed import PORT as FEED_PORT, PictureFeed
from ping_pong_sim.simulation.table_scene import launch

PORT = 5555
CLOCK_EVERY_STEPS = 8
SERVE_AFTER_S = 0.2
SERVE_KEYS = ('seed', 'case', 'throw')
STARTUP_LIMIT_S = 60
# Gravity and air change the ball's speed by about 0.01 m/s per step; contacts by far more.
CONTACT_SPEED_CHANGE_M_S = 0.2
PRACTICE_SWING = dict(
    kind='swing',
    plan=dict(
        hit_time_s=0.5,
        contact_position=[1.5, 0.1, 0.3],
        normal=[-0.8, 0.0, 0.6],
        surface_velocity=[-1.0, 0.0, 0.5],
    ),
)

PRACTICE_PATH = dict(
    kind='path',
    times_s=[0.1, 0.2],
    positions=[[1.5, 0.0, 0.4], [1.4, 0.0, 0.4]],
    velocities=[[0.0, 0.0, 0.0], [-1.0, 0.0, 0.0]],
    rotations=[[0.0, 0.0, 0.0, 1.0], [0.0, 0.1, 0.0, 1.0]],
)


class RealTimePace:
    """Hold each step until its real time has come, and make up for late steps.

    Gazebo's own pacing skips a beat after every late step, so on a busy computer its
    clock falls further and further behind.
    """

    def __init__(self):
        self.started = None
        self.largest_lag_s = 0.0

    def restart(self, table_s):
        self.started = time.perf_counter() - table_s
        self.largest_lag_s = 0.0

    def wait_until(self, table_s):
        if self.started is None:
            self.restart(table_s)
        ahead = self.started + table_s - time.perf_counter()
        if ahead > 0:
            time.sleep(ahead)
        else:
            self.largest_lag_s = max(self.largest_lag_s, -ahead)


class LiveBall:
    """Gazebo add-on called before each physics step. Times are seconds after the serve."""

    def __init__(self, start, rackets, send_clock):
        self.position, self.velocity, self.spin = start
        self.rackets = rackets
        self.send_clock = send_clock
        self.air = Aerodynamics()
        self.commands = SimpleQueue()
        self.serve_at_s = None
        self.serve_requested = False
        self.ball = None
        self.steps = 0
        self.path = []
        self.racket_paths = {side: [] for side in rackets}
        self.real_s = []
        self.pace = RealTimePace()

    def _connect(self, ecm):
        from gz.sim import World, world_entity

        world = World(world_entity(ecm))
        for racket in self.rackets.values():
            racket.connect(world, ecm)
        self.ball = find_link(world, ecm, 'ball', 'link')
        self.ball.enable_velocity_checks(ecm, True)

    def step(self, info, ecm):
        from gz.math import Vector3d

        if self.ball is None:
            self._connect(ecm)
        after = info.sim_time.total_seconds()
        self.pace.wait_until(after)
        if self.serve_requested and self.serve_at_s is None:
            self.serve_at_s = after + SERVE_AFTER_S
        # Before the serve the rackets wait, and the ball is held where it starts.
        now = -1.0 if self.serve_at_s is None else after - STEP_S - self.serve_at_s
        while not self.commands.empty():
            side, record = self.commands.get()
            self.rackets[side].command(record, now)
        places = {side: racket.move(ecm, now) for side, racket in self.rackets.items()}
        ball = self.ball
        if now < -STEP_S / 2:
            ball.set_linear_velocity(ecm, Vector3d(0, 0, 0))
        else:
            if not self.path:
                self.pace.restart(after)
                ball.set_linear_velocity(ecm, Vector3d(*map(float, self.velocity)))
                ball.set_angular_velocity(ecm, Vector3d(*map(float, self.spin)))
                self.path.append([now, *self.position, *self.velocity, *self.spin])
            else:
                self.path.append([now, *self._push_ball(ecm, ball)])
            self.real_s.append(time.perf_counter())
            for side, place in places.items():
                self.racket_paths[side].append(place)
        self.steps += 1
        if self.steps % CLOCK_EVERY_STEPS == 0 and self.serve_at_s is not None:
            self.send_clock(now)

    def _push_ball(self, ecm, ball):
        """Apply the air force to the ball and return its true state."""
        from gz.math import Vector3d

        place = ball.world_pose(ecm).pos()
        moving, turning = ball.world_linear_velocity(ecm), ball.world_angular_velocity(ecm)
        velocity = (moving.x(), moving.y(), moving.z())
        spin = (turning.x(), turning.y(), turning.z())
        force, torque = self.air.wrench(velocity, spin)
        ball.add_world_wrench(ecm, Vector3d(*force), Vector3d(*torque))
        return place.x(), place.y(), place.z(), *velocity, *spin


def contacts(path, racket_paths):
    """Name each sudden change of the ball's velocity by where it happened."""
    rows = np.asarray(path)
    jumps = np.linalg.norm(np.diff(rows[:, 4:7], axis=0), axis=1) > CONTACT_SPEED_CHANGE_M_S
    found = []
    for index in np.flatnonzero(jumps) + 1:
        when, position = rows[index, 0], rows[index, 1:4]
        if found and when - found[-1]['time_s'] < 0.004:
            found[-1]['velocity_after'] = rows[index, 4:7].tolist()
            found[-1]['spin_after'] = rows[index, 7:10].tolist()
            continue
        near = [
            s for s, places in racket_paths.items() if math.dist(position, places[index]) < 0.16
        ]
        if near:
            name = 'racket'
        elif position[2] < -0.5:
            name = 'floor'
        elif abs(position[0]) < 0.06:
            name = 'net'
        elif abs(position[2] - RADIUS) < 0.02:
            name = 'table'
        else:
            name = 'other'
        found.append(
            dict(
                time_s=float(when),
                object=name,
                side=near[0] if near else None,
                position=position.tolist(),
                velocity_before=rows[index - 1, 4:7].tolist(),
                spin_before=rows[index - 1, 7:10].tolist(),
                velocity_after=rows[index, 4:7].tolist(),
                spin_after=rows[index, 7:10].tolist(),
            )
        )
    return found


def strokes(commands, path, racket_path):
    """How far each swing's racket was from its planned place at the planned hit."""
    times = [row[0] for row in path]
    made = []
    for command in commands:
        if command['kind'] != 'swing' or not command['accepted']:
            continue
        index = bisect_left(times, command['hit_time_s'] - STEP_S / 2)
        if index < len(times):
            off = math.dist(racket_path[index], command['racket_position'])
            made.append(dict(hit_time_s=command['hit_time_s'], racket_off_m=off))
    return made


def measured_speed(path, real_s):
    """Table time passed for each second of real time."""
    last = min(len(path), len(real_s)) - 1
    return path[last][0] / (real_s[last] - real_s[0]) if last > 0 else None


def starting_state(request):
    """A normal serve of the rally gallery, or an explicit throw for a calibration."""
    if 'throw' in request:
        throw = request['throw']
        return tuple(np.array(throw[key], float) for key in ('position', 'velocity', 'spin'))
    return launch(request['seed'], request['case'], receive=True)


class Player:
    """One connected controller: its side of the table, its racket and its own pictures."""

    def __init__(self, connection):
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.link = MessageLink(connection)
        message = self.link.receive()
        if message is None:
            raise ConnectionError('a controller left before asking for a game')
        self.request, _ = message
        self.side = self.request.get('side', 1)
        self.has_arm = bool(self.request.get('arms'))
        self.racket = (ArmRacket if self.has_arm else CommandedRacket)(self.side)
        self.outgoing = SimpleQueue()
        self.sender = threading.Thread(target=self._send_all, daemon=True)

    def plays_with(self, other):
        """Whether both controllers asked for the same game.

        Each has its own side and racket. One may leave the choice of the serve to the other.
        """
        mine, theirs = ({**p.request, 'side': None, 'racket': None} for p in (self, other))
        if not (self.chooses_serve and other.chooses_serve):
            for request in (mine, theirs):
                for key in SERVE_KEYS:
                    request.pop(key, None)
        return mine == theirs

    @property
    def chooses_serve(self):
        return any(key in self.request for key in SERVE_KEYS)

    def turn_away(self):
        with suppress(OSError):
            self.link.send(dict(kind='busy'))
            self.link.connection.shutdown(socket.SHUT_RDWR)

    def _send_all(self):
        while (item := self.outgoing.get()) is not None:
            self.link.send(*item)

    def listen(self, commands, news):
        """Pass on every racket command; tell the game about anything else."""
        with suppress(OSError):
            while (message := self.link.receive()) is not None:
                record, _ = message
                if record['kind'] in ('serve', 'finished'):
                    news.put((self.side, record['kind']))
                else:
                    commands.put((self.side, record))
        news.put((self.side, 'disconnected'))


def join_players(first, server):
    """The first controller says how many robots play; wait for the others to connect.

    A controller that wants another game is turned away, and may try again later.
    """
    players, limit = [first], time.monotonic() + STARTUP_LIMIT_S
    while len(players) < first.request.get('robots', 1):
        wait = max(0.0, limit - time.monotonic())
        ready = select.select([server, first.link.connection], [], [], wait)[0]
        if not ready:
            raise RuntimeError('the other robot did not connect')
        if first.link.connection in ready:
            # It has nothing to say before the game starts, so it has disconnected.
            raise ConnectionError('the first robot left before the game started')
        with suppress(ConnectionError):
            player = Player(server.accept()[0])
            if player.plays_with(first):
                players.append(player)
            else:
                player.turn_away()
    if len({player.side for player in players}) < len(players):
        raise ValueError('two robots asked for the same side')
    return players


def serve_choice(players):
    """The request of the controller that chose the serve."""
    for player in players:
        if player.chooses_serve:
            return player.request
    raise ValueError('no robot chose a serve')


def wait_for_all(players, news, kind):
    waiting = {player.side for player in players}
    while waiting:
        side, said = news.get()
        if said != kind:
            raise ConnectionError(f'robot {side:+d} {said} while waiting for "{kind}"')
        waiting.discard(side)


def play(connection, server, feed_server):
    """Play one ball, send its true path once every controller is finished, and exit."""
    from gz.msgs.image_pb2 import Image
    from gz.sim import TestFixture
    from gz.transport import Node

    # The first command would otherwise load its code while the ball is flying.
    for racket in (CommandedRacket, ArmRacket):
        for kind in ('swing', 'prepare'):
            practice = racket(1)
            practice.command(dict(PRACTICE_SWING, kind=kind), 0.0)
            practice.next_target(0.0)
    CommandedRacket(1).command(PRACTICE_PATH, 0.0)
    players = join_players(Player(connection), server)
    start = starting_state(serve_choice(players))
    for player in players:
        if 'racket' in player.request:
            player.racket.hold(**player.request['racket'])

    def send_clock(now):
        for player in players:
            player.outgoing.put((dict(kind='clock', time_s=now), b''))

    feed = PictureFeed(feed_server)
    game = LiveBall(start, {player.side: player.racket for player in players}, send_clock)
    seen = {}

    def on_picture(player, camera):
        seen[player.side, camera] = 0

        def receive(message):
            seen[player.side, camera] += 1
            data = message.data
            if camera == 0:
                feed.offer(player.side, message.width, message.height, data)
            if game.serve_at_s is None:
                return
            stamp = message.header.stamp
            when = stamp.sec + stamp.nsec / 1e9 - game.serve_at_s
            if when >= 0:
                size = dict(width=message.width, height=message.height)
                player.outgoing.put(
                    (dict(kind='picture', camera=camera, time_s=when, **size), data)
                )

        return receive

    with tempfile.NamedTemporaryFile('w', suffix='.sdf') as world:
        world.write(
            world_sdf(
                cameras=[index for player in players for index in SIDE_CAMERAS[player.side]],
                step_s=STEP_S,
                ball=tuple(start[0]),
                moving_rackets=[player.side for player in players],
                arms={player.side: arm_sdf(player.side) for player in players if player.has_arm},
                speed=0,
            )
        )
        world.flush()
        fixture = TestFixture(world.name)
        fixture.on_pre_update(game.step)
        fixture.finalize()
    node = Node()
    for player in players:
        # A robot receives only its own two cameras, and knows them as 0 and 1.
        for camera, index in enumerate(SIDE_CAMERAS[player.side]):
            node.subscribe(Image, camera_topic(index), on_picture(player, camera))
    server = fixture.server()
    server.run(False, 0, False)
    limit = time.monotonic() + STARTUP_LIMIT_S
    while min(seen.values()) < 3:
        if time.monotonic() > limit:
            raise RuntimeError('Gazebo cameras did not start')
        time.sleep(0.05)
    news = SimpleQueue()
    for player in players:
        player.sender.start()
        player.link.send(dict(kind='cameras_ready'))
        threading.Thread(target=player.listen, args=(game.commands, news), daemon=True).start()
    wait_for_all(players, news, 'serve')
    # Clearing garbage would stop the table for milliseconds; this process ends with the game.
    gc.collect()
    gc.disable()
    game.serve_requested = True
    wait_for_all(players, news, 'finished')
    # Preparing the report slows the table down, so read how well it kept time first.
    path, largest_lag_s = list(game.path), game.pace.largest_lag_s
    report = dict(
        kind='truth',
        path=[[round(float(v), 5) for v in row] for row in path[::4]],
        contacts=contacts(path, game.racket_paths) if len(path) > 1 else [],
        largest_lag_s=largest_lag_s,
        speed=measured_speed(path, game.real_s),
    )
    for player in players:
        player.outgoing.put(None)
        player.sender.join()
        player.link.send(
            dict(
                report,
                commands=player.racket.received,
                racket_error_m=player.racket.tracking_error_m() if path else 0.0,
                strokes=strokes(player.racket.received, path, game.racket_paths[player.side]),
                joints=player.racket.joint_path(),
            )
        )
        player.link.connection.shutdown(socket.SHUT_WR)
    # Taking Gazebo apart from Python can hang, so leave without doing it.
    os._exit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=PORT)
    args = parser.parse_args()
    os.environ.setdefault('GZ_IP', '127.0.0.1')
    os.environ.setdefault('LP_NUM_THREADS', '3')
    with (
        socket.create_server((args.host, args.port)) as server,
        socket.create_server((args.host, FEED_PORT)) as feed_server,
    ):
        print('Gazebo table is waiting for a controller', flush=True)
        while True:
            connection, _ = server.accept()
            # A fresh process gives every serve a fresh Gazebo.
            child = os.fork()
            if child == 0:
                sys.setswitchinterval(0.0005)
                try:
                    play(connection, server, feed_server)
                except Exception as error:  # noqa: BLE001 - report it, then serve the next one
                    print(f'serve failed: {error!r}', file=sys.stderr, flush=True)
                    # Leaving this block would let Python take Gazebo apart, which can hang.
                    os._exit(1)
                finally:
                    os._exit(1)
            connection.close()
            os.waitpid(child, 0)


if __name__ == '__main__':
    main()
