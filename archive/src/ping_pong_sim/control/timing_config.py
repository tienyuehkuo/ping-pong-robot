"""Timing configuration and validation, independent of scheduler implementations."""

from __future__ import annotations
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TimingConfig:
    delivery_ms: float = 20.0
    jitter_ms: float = 5.0
    command_ms: float = 5.0
    reaction_ms: float = 10.0
    detection_extra_ms: float = 0.0
    solver_extra_ms: float = 0.0
    hit_time_s: float = 0.45
    queue_policy: str = 'fifo'
    scheduler: str = 'concurrent'
    estimator_refresh: bool = False
    anytime: bool = False
    rail_loops: bool = False
    receive_after_bounce: bool = False
    receiving_side: int = 1
    launch_set: str = 'auto'
    surfaces: str = 'mujoco'

    def __post_init__(self):
        if self.queue_policy == 'latest':
            object.__setattr__(self, 'queue_policy', 'fifo')
        _validate(self)


def timing_query_values(query, *, physical=False):
    """Parse shared demo query fields without treating booleans as floats."""
    values = {}
    for key in TimingConfig.__dataclass_fields__:
        if key not in query:
            continue
        value = query[key][0]
        if key in ('estimator_refresh', 'anytime', 'rail_loops', 'receive_after_bounce'):
            if value not in ('true', 'false', '1', '0'):
                raise ValueError(f'{key} must be true or false')
            values[key] = value in ('true', '1')
        else:
            values[key] = (
                value
                if key in ('queue_policy', 'scheduler', 'launch_set', 'surfaces')
                else float(value)
            )
    if physical and 'receive_after_bounce' not in values:
        values['receive_after_bounce'] = not any(
            values.get(k) for k in ('anytime', 'rail_loops', 'estimator_refresh')
        )
    if values.get('receive_after_bounce') and 'hit_time_s' not in values:
        values['hit_time_s'] = 1.2
    return values


def _validate(config: TimingConfig) -> None:
    if config.launch_set not in ('auto', 'stress', 'receive_v1'):
        raise ValueError('launch_set must be auto, stress or receive_v1')
    if config.surfaces not in ('mujoco', 'gazebo'):
        raise ValueError('surfaces must be mujoco or gazebo')
    if type(config.receive_after_bounce) is not bool:
        raise ValueError('receive_after_bounce must be boolean')
    if isinstance(config.receiving_side, bool) or config.receiving_side not in (-1, 1):
        raise ValueError('receiving_side must be -1 or +1')
    if config.receive_after_bounce and (
        config.anytime or config.rail_loops or config.estimator_refresh
    ):
        raise ValueError('receive mode uses the established finish-then-latest solver policy')
    if type(config.rail_loops) is not bool:
        raise ValueError('rail_loops must be boolean')
    if config.rail_loops and (
        config.anytime or config.estimator_refresh or config.scheduler != 'concurrent'
    ):
        raise ValueError('rail_loops requires concurrent mode without anytime or estimator_refresh')
    if type(config.anytime) is not bool:
        raise ValueError('anytime must be boolean')
    if config.anytime and (config.estimator_refresh or config.scheduler != 'concurrent'):
        raise ValueError('anytime requires concurrent mode without restart-only refresh')
    if type(config.estimator_refresh) is not bool:
        raise ValueError('estimator_refresh must be boolean')
    for name in (
        'delivery_ms',
        'jitter_ms',
        'command_ms',
        'reaction_ms',
        'detection_extra_ms',
        'solver_extra_ms',
    ):
        value = getattr(config, name)
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value < 0
            or value > 1000
        ):
            raise ValueError(f'{name} must be finite and in [0, 1000]')
    lower, upper = (0.85, 1.4) if config.receive_after_bounce else (0.32, 0.45)
    if not math.isfinite(config.hit_time_s) or not lower <= config.hit_time_s <= upper:
        raise ValueError(f'hit_time_s must be finite and in [{lower}, {upper}]')
    if config.scheduler not in ('concurrent', 'serial'):
        raise ValueError('scheduler must be concurrent or serial')
    if config.queue_policy != 'fifo':
        raise ValueError("queue_policy must be 'fifo' (legacy 'latest' is normalized)")
