"""Headless native Gazebo physics gate (also suitable for CTest).

Example: python -m ping_pong_sim.experiments.gazebo_native_physics_test \
    --plugin-path /path/to/native/build
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np

from importlib.resources import files

from ping_pong_sim.simulation.gazebo_ball_diagnostic import BallBounceDiagnostic
from ping_pong_sim.simulation.gazebo_transport import contact_rows


class NativePhysicsFailure(RuntimeError):
    """Native Gazebo evidence did not meet the physics gate."""


CLEARANCES_M = (0.1, 0.3, 0.6)
NATIVE_PHYSICS = dict(
    engine='dartsim', contact_profile='sdf-materials', aerodynamics_profile='none-native-only'
)


def assemble_native_world(source: str | bytes) -> str:
    """Keep the supplied world physics/contact assets, but omit robot and cameras."""
    root = ET.fromstring(source)
    for world in root.findall('world'):
        for child in list(world):
            if child.tag == 'include':
                world.remove(child)
            elif child.tag == 'model' and child.get('name', '').startswith('camera_'):
                world.remove(child)
        # No camera sensors remain, so the rendering-backed Sensors system is
        # unnecessary. Keep the independent Contact system and ball contact sensor.
        for plugin in list(world.findall('plugin')):
            if plugin.get('name') == 'gz::sim::systems::Sensors':
                world.remove(plugin)
    return ET.tostring(root, encoding='unicode')


class _NativeRun:
    def __init__(self, process, node, publisher, types, diagnostic, lock, latest, log=None):
        self.process, self.node, self.publisher, self.types = process, node, publisher, types
        self.diagnostic, self.lock, self.latest = diagnostic, lock, latest
        self.log = log

    def close(self):
        try:
            self.node.unsubscribe('/ping_pong/telemetry')
            self.node.unsubscribe('/ping_pong/contacts')
        except Exception:
            pass
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)

        if self.log is not None:
            self.log.close()


def _start_native(world_path: Path, plugin_path: Path, *, popen=subprocess.Popen):
    executable = shutil.which('gz')
    if executable is None:
        raise NativePhysicsFailure('Gazebo unavailable: executable "gz" was not found')
    env = os.environ.copy()
    partition = 'ping_pong_native_gate_' + uuid.uuid4().hex
    env['GZ_PARTITION'] = partition  # set before importing/constructing transport Node
    old = env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = str(plugin_path) + (os.pathsep + old if old else '')
    log = world_path.with_suffix('.log').open('w+')
    process = popen(
        [executable, 'sim', '-s', '-r', str(world_path)],
        env=env,
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    try:
        import importlib

        original_partition = os.environ.get('GZ_PARTITION')
        try:
            os.environ['GZ_PARTITION'] = partition
            transport = importlib.import_module('gz.transport')
            string_msg = getattr(importlib.import_module('gz.msgs.stringmsg_pb2'), 'StringMsg')
            contacts_msg = getattr(importlib.import_module('gz.msgs.contacts_pb2'), 'Contacts')
            node = transport.Node()
        finally:
            if original_partition is None:
                os.environ.pop('GZ_PARTITION', None)
            else:
                os.environ['GZ_PARTITION'] = original_partition
        publisher = node.advertise('/ping_pong/command', string_msg)
        if not publisher:
            raise NativePhysicsFailure('could not advertise native command topic')
        lock = threading.Lock()
        latest = {'ready': threading.Event(), 'samples': [], 'errors': []}

        def telemetry(message):
            try:
                sample = json.loads(message.data)
                if sample.get('plugin_status') == 'ready':
                    latest['ready'].set()
                if sample.get('plugin_status') == 'launched':
                    sample['plugin_status'] = {'trial': sample.get('trial'), 'launched': True}
                with lock:
                    latest['samples'].append(sample)
                    if len(latest['samples']) > 5000:
                        del latest['samples'][:1000]
                    diag = latest.get('diagnostic')
                    if diag:
                        diag.observe_telemetry(sample)
            except Exception as exc:
                latest['errors'].append(f'telemetry: {type(exc).__name__}: {exc}')

        def contacts(message):
            try:
                rows = contact_rows(message)
                with lock:
                    diag = latest.get('diagnostic')
                    if diag:
                        diag.observe_contacts(rows)
            except Exception as exc:
                latest['errors'].append(f'contacts: {type(exc).__name__}: {exc}')

        if not node.subscribe(string_msg, '/ping_pong/telemetry', telemetry):
            raise NativePhysicsFailure('could not subscribe to telemetry')
        if not node.subscribe(contacts_msg, '/ping_pong/contacts', contacts):
            raise NativePhysicsFailure('could not subscribe to contacts')
        return _NativeRun(
            process, node, publisher, {'StringMsg': string_msg}, None, lock, latest, log
        )
    except Exception:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)
        log.close()
        raise


def flight_reference_errors(samples):
    """Compare native free flight with independent closed-form ballistic motion."""
    if len(samples) < 2 or samples[-1]['time_s'] - samples[0]['time_s'] < 0.1 - 1e-9:
        raise NativePhysicsFailure('at least 100 ms of acknowledged flight required')
    first = samples[0]
    initial = np.asarray(
        [first['ball_position'], first['ball_velocity'], first['ball_spin']], dtype=float
    )
    if (
        initial.shape != (3, 3)
        or not np.isfinite(initial).all()
        or not math.isfinite(first['time_s'])
    ):
        raise NativePhysicsFailure(
            'initial flight state must contain finite three-vectors and time'
        )
    position, velocity, spin = initial
    gravity = np.array([0.0, 0.0, -9.81])
    max_position, max_velocity, max_spin = 0.0, 0.0, 0.0
    previous_time = first['time_s']
    for sample in samples[1:]:
        if not math.isfinite(sample['time_s']) or sample['time_s'] <= previous_time:
            raise NativePhysicsFailure('flight timestamps must be finite and increasing')
        previous_time = sample['time_s']
        dt = sample['time_s'] - first['time_s']
        expected_position = position + dt * velocity + 0.5 * dt * dt * gravity
        expected_velocity = velocity + dt * gravity
        observed = np.asarray(
            [sample['ball_position'], sample['ball_velocity'], sample['ball_spin']], dtype=float
        )
        if observed.shape != (3, 3) or not np.isfinite(observed).all():
            raise NativePhysicsFailure('flight state must contain finite three-vectors')
        max_position = max(max_position, float(np.linalg.norm(expected_position - observed[0])))
        max_velocity = max(max_velocity, float(np.linalg.norm(expected_velocity - observed[1])))
        max_spin = max(max_spin, float(np.linalg.norm(spin - observed[2])))
    return dict(
        max_position_error_m=max_position,
        max_velocity_error_m_s=max_velocity,
        max_spin_error_rad_s=max_spin,
    )


def require_native_physics(samples):
    """Reject an older/custom-physics plugin rather than accepting its trajectory."""
    if not samples or any(
        any(sample.get('physics', {}).get(key) != value for key, value in NATIVE_PHYSICS.items())
        for sample in samples
    ):
        raise NativePhysicsFailure('native-only DART/SDF physics metadata required')


def run_gate(
    plugin_path: str | Path,
    *,
    timeout_s: float = 30.0,
    popen=subprocess.Popen,
    clock=time.monotonic,
):
    """Run each declared drop exactly once; always tear down Gazebo and temp files."""
    if isinstance(timeout_s, bool) or not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError('positive wall timeout required')
    plugin_path = Path(plugin_path).resolve()
    if not plugin_path.is_dir():
        raise NativePhysicsFailure(f'native plugin directory does not exist: {plugin_path}')
    world_xml = files('ping_pong_sim.data').joinpath('gazebo/return.sdf').read_text()
    deadline = clock() + timeout_s
    run = None
    reports = []
    with tempfile.TemporaryDirectory(prefix='gazebo-native-physics-') as temp:
        world_path = Path(temp) / 'native-physics.sdf'
        world_path.write_text(assemble_native_world(world_xml), encoding='utf-8')
        try:
            run = _start_native(world_path, plugin_path, popen=popen)
            remaining = deadline - clock()
            if remaining <= 0 or not run.latest['ready'].wait(remaining):
                raise NativePhysicsFailure('native plugin readiness timeout (status never ready)')
            for trial, clearance in enumerate(CLEARANCES_M):
                if run.process.poll() is not None:
                    raise NativePhysicsFailure(
                        f'gz sim exited with status {run.process.returncode}'
                    )
                diag = BallBounceDiagnostic(trial, clearance_m=clearance)
                with run.lock:
                    run.latest['diagnostic'] = diag
                command = {
                    'action': 'launch',
                    'trial': trial,
                    'position': [-0.6, 0.0, 0.76 + 0.02 + clearance],
                    'velocity': [0.0, 0.0, 0.0],
                    'spin': [0.0, 0.0, 0.0],
                    'diagnostic': True,
                }
                msg = run.types['StringMsg']()
                msg.data = json.dumps(command, allow_nan=False)
                if not run.publisher.publish(msg):
                    raise NativePhysicsFailure(f'trial {trial}: launch publication failed')
                while clock() < deadline:
                    if run.process.poll() is not None:
                        raise NativePhysicsFailure(
                            f'trial {trial}: gz sim exited with status {run.process.returncode}'
                        )
                    with run.lock:
                        state = diag.status()
                    if state['phase'] in ('finished', 'failed'):
                        break
                    time.sleep(min(0.005, max(0.0, deadline - clock())))
                with run.lock:
                    state = diag.status()
                if state['phase'] != 'finished' or not state['passed']:
                    raise NativePhysicsFailure(f'trial {trial} clearance={clearance}: {state}')
                # Contact evidence still comes from the native Contact system;
                # a custom solver callback is neither installed nor required.
                with run.lock:
                    samples = [s for s in run.latest['samples'] if s.get('trial') == trial]
                require_native_physics(samples)
                reports.append(
                    {
                        'trial': trial,
                        'clearance_m': clearance,
                        'diagnostic': state,
                        'physics': NATIVE_PHYSICS.copy(),
                    }
                )
                with run.lock:
                    run.latest['diagnostic'] = None
            flight_trial = len(CLEARANCES_M)
            msg = run.types['StringMsg']()
            msg.data = json.dumps(
                dict(
                    action='launch',
                    trial=flight_trial,
                    position=[-0.6, 0.0, 3.0],
                    velocity=[8.0, 0.0, 0.0],
                    spin=[0.0, 100.0, 0.0],
                    diagnostic=True,
                )
            )
            if not run.publisher.publish(msg):
                raise NativePhysicsFailure('flight launch publication failed')
            flight = []
            while clock() < deadline:
                if run.process.poll() is not None:
                    raise NativePhysicsFailure('Gazebo exited during flight check')
                with run.lock:
                    flight = [
                        s
                        for s in run.latest['samples']
                        if s.get('trial') == flight_trial
                        and (
                            s.get('plugin_status') == 'launched'
                            or isinstance(s.get('plugin_status'), dict)
                        )
                    ]
                if len(flight) > 1 and flight[-1]['time_s'] - flight[0]['time_s'] >= 0.1:
                    break
                time.sleep(min(0.005, max(0.0, deadline - clock())))
            require_native_physics(flight)
            errors = flight_reference_errors(flight)
            if (
                errors['max_position_error_m'] > 0.002
                or errors['max_velocity_error_m_s'] > 0.02
                or errors['max_spin_error_rad_s'] > 0.02
            ):
                raise NativePhysicsFailure(f'native ballistic flight mismatch: {errors}')
            if run.latest['errors']:
                raise NativePhysicsFailure(str(run.latest['errors'][-4:]))
        except Exception as exc:
            log_path = world_path.with_suffix('.log')
            tail = log_path.read_text(errors='replace')[-4000:] if log_path.exists() else ''
            raise NativePhysicsFailure(f'{exc}\nNative output: {tail}') from exc
        finally:
            if run is not None:
                run.close()
    return {
        'passed': True,
        'scope': 'headless_native_gazebo_dart_ball_physics',
        'trials': reports,
        'ballistic_flight': errors,
        'wall_timeout_s': timeout_s,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--plugin-path', required=True, help='directory containing libping_pong_gazebo_native.so'
    )
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args(argv)
    try:
        result = run_gate(args.plugin_path, timeout_s=args.timeout)
    except Exception as exc:
        result = {'passed': False, 'error': f'{type(exc).__name__}: {exc}'}
    print(json.dumps(result, allow_nan=False))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
