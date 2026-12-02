"""无风、无延迟、无饱和的理想 NED 质点闭环。"""
import math
from typing import NamedTuple

from ..algorithms.guidance import GRAVITY, L1TrajectoryTracker


class Sample(NamedTuple):
    time_s: float
    position: tuple
    velocity: tuple
    load_ned: tuple
    rp_idx: int
    rp_prop: float


def _advance(values, rates, interval):
    return tuple(value + rate * interval for value, rate in zip(values, rates))


def _acceleration(load):
    return (GRAVITY * load[0], GRAVITY * load[1], GRAVITY * (load[2] + 1.))


def simulate_ideal(waypoints, position, velocity, *, L1_distance=60., dt=0.02,
                   max_time=180., terminal_radius=2., record_midpoint=None):
    """返回 (采样记录, 是否进入终点球)。积分中不使用规划时间戳修正状态。"""
    if not all(math.isfinite(value) and value > 0 for value in (dt, max_time, terminal_radius)):
        raise ValueError('步长、时限和终点容差必须为有限正数')
    tracker = L1TrajectoryTracker(waypoints, L1_distance)
    endpoint = waypoints[-1][2:]
    samples = []
    position, velocity = tuple(position), tuple(velocity)
    for index in range(math.ceil(max_time / dt) + 1):
        time = min(index * dt, max_time)
        load = tracker.step(position, velocity)
        samples.append(Sample(time, position, velocity, load, tracker.rp_idx, tracker.rp_prop))
        if tracker.rp_idx >= len(waypoints)-1 and math.dist(position, endpoint) <= terminal_radius:
            return samples, True
        interval = min(dt, max_time - time)
        if interval <= 0:
            break
        mid_position = _advance(position, velocity, interval / 2)
        mid_velocity = _advance(velocity, _acceleration(load), interval / 2)
        mid_load = tracker.step(mid_position, mid_velocity)
        if record_midpoint is not None:
            record_midpoint(time, time + interval, mid_load)
        position = _advance(position, mid_velocity, interval)
        velocity = _advance(velocity, _acceleration(mid_load), interval)
    return samples, False
