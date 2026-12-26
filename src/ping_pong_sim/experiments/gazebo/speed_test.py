"""Measure whether Gazebo and its cameras keep up with real time in this container.

Run inside the `gazebo` container. No controller, swing or air force is involved.
"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

from ping_pong_sim.simulation.gazebo_world import CAMERA_RATE_HZ, camera_topic, world_sdf

# Too many drawing threads wait for each other, and leave less for the controllers.
DRAW_THREADS = 3
VARIANTS = {
    'detailed': dict(shadows=True, smoothing=4, draw_threads=None),
    'plain': dict(draw_threads=None),
    'plain_3_threads': dict(),
    'medium_pictures': dict(width=480, height=360),
    'one_robot': dict(cameras=(0, 1)),
    'no_cameras': dict(cameras=()),
}
STARTUP_LIMIT_S = 60
SETTLE_S = 2.0


def cpu_seconds():
    """Processor time used by everything in this container."""
    for line in Path('/sys/fs/cgroup/cpu.stat').read_text().splitlines():
        name, value = line.split()
        if name == 'usage_usec':
            return int(value) / 1e6
    raise RuntimeError('no processor accounting in this container')


def seconds(stamp):
    return stamp.sec + stamp.nsec / 1e9


def quantile(values, q):
    ordered = sorted(values)
    return ordered[round(q * (len(ordered) - 1))]


def summarize(clock, pictures, started, ended, cpu_s):
    """Compare simulated with real progress between two real times.

    `clock` and each camera's list hold (arrival time, simulated time) pairs.
    """
    clock = [row for row in clock if started <= row[0] <= ended]
    wall = clock[-1][0] - clock[0][0]
    # The least delayed clock message is the best estimate of when time zero was.
    zero = min(arrival - simulated for arrival, simulated in clock)
    result = dict(
        speed=(clock[-1][1] - clock[0][1]) / wall,
        cpus_used=cpu_s / (ended - started),
        expected_pictures_per_s=CAMERA_RATE_HZ * len(pictures),
    )
    kept = [[row for row in rows if started <= row[0] <= ended] for rows in pictures]
    if not kept:
        return result
    late = [arrival - simulated - zero for rows in kept for arrival, simulated in rows]
    gaps = [b[0] - a[0] for rows in kept for a, b in zip(rows, rows[1:])]
    return dict(
        result,
        pictures_per_s=sum(map(len, kept)) / (ended - started),
        picture_late_ms={
            name: 1000 * quantile(late, q) for name, q in (('median', 0.5), ('p99', 0.99))
        },
        longest_picture_gap_ms=1000 * max(gaps),
    )


def measure(name, duration_s, save_pictures=None):
    from gz.msgs.image_pb2 import Image
    from gz.msgs.world_stats_pb2 import WorldStatistics
    from gz.transport import Node

    os.environ.setdefault('GZ_IP', '127.0.0.1')
    options = dict(VARIANTS[name])
    threads = options.pop('draw_threads', DRAW_THREADS)
    environment = dict(os.environ, **({'LP_NUM_THREADS': str(threads)} if threads else {}))
    cameras = len(options.get('cameras', range(4)))
    clock, pictures, latest = [], [[] for _ in range(cameras)], {}
    node = Node()

    def on_picture(index):
        def receive(message):
            pictures[index].append((time.perf_counter(), seconds(message.header.stamp)))
            latest[index] = message

        return receive

    node.subscribe(
        WorldStatistics,
        '/world/ping_pong/stats',
        lambda message: clock.append((time.perf_counter(), seconds(message.sim_time))),
    )
    for index in range(cameras):
        node.subscribe(Image, camera_topic(index), on_picture(index))
    with tempfile.TemporaryDirectory() as folder:
        world = Path(folder, 'world.sdf')
        world.write_text(world_sdf(**options))
        log = Path(folder, 'gazebo.log')
        with log.open('w') as output:
            server = subprocess.Popen(
                ['gz', 'sim', '-s', '-r', '--headless-rendering', str(world)],
                stdout=output,
                stderr=subprocess.STDOUT,
                env=environment,
                start_new_session=True,
            )
            try:
                limit = time.perf_counter() + STARTUP_LIMIT_S
                while not clock or not all(pictures):
                    if server.poll() is not None or time.perf_counter() > limit:
                        raise RuntimeError(f'{name} did not start:\n{log.read_text()[-3000:]}')
                    time.sleep(0.1)
                time.sleep(SETTLE_S)
                started, cpu = time.perf_counter(), cpu_seconds()
                time.sleep(duration_s)
                ended, cpu = time.perf_counter(), cpu_seconds() - cpu
            finally:
                os.killpg(server.pid, 9)
                server.wait()
    if save_pictures:
        save_pictures.mkdir(parents=True, exist_ok=True)
        for index, message in latest.items():
            header = f'P6 {message.width} {message.height} 255\n'.encode()
            Path(save_pictures, f'{name}-{index}.ppm').write_bytes(header + message.data)
    return summarize(clock, pictures, started, ended, cpu)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('variants', nargs='*', choices=list(VARIANTS), help='default: all')
    parser.add_argument('--duration', type=float, default=10.0, help='real seconds to measure')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--save-pictures', type=Path, help='folder for one picture per camera')
    args = parser.parse_args()
    results = dict(cpus=os.cpu_count(), variants={})
    # Not an argparse default: before Python 3.14 it can reject a list as an invalid choice.
    for name in args.variants or VARIANTS:
        row = measure(name, args.duration, args.save_pictures)
        results['variants'][name] = row
        print(name, json.dumps(row), flush=True)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
