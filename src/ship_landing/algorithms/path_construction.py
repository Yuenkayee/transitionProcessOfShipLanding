"""恒速北航舰船的两段式航路；NED 位置为米，时间为秒。"""

import math
from typing import NamedTuple


class Waypoint(NamedTuple):
    name: str
    time_s: float
    north_m: float
    east_m: float
    down_m: float


def _sample_segment(start, end, spacing):
    length = math.dist(start[2:], end[2:])
    lower = max(1, math.floor(length / spacing))
    count = min((lower, lower + 1), key=lambda num: abs(length / num - spacing))
    for index in range(1, count):
        fraction = index / count
        yield Waypoint(f'{start.name}{index}', *(left + (right - left) * fraction
                       for left, right in zip(start[1:], end[1:])))
    yield end


def construct_route(a0, radius_nm, angle_ship, v_heli=100, v_ship=30,
                    h=50, d1=500, d2=150, delta_wayPoint=50.):
    """angle_ship 的绝对值为船到机矢量与北向的三维夹角，正/负表示东/西侧。"""
    north, east, down = a0
    if not math.isfinite(delta_wayPoint) or delta_wayPoint <= 0:
        raise ValueError('delta_wayPoint 必须为有限正数（米）')
    if not all(map(math.isfinite, (*a0, radius_nm, angle_ship, v_heli, v_ship, h, d1, d2))):
        raise ValueError('参数必须为有限数')
    radius = radius_nm * 1852
    if not (abs(angle_ship) <= math.pi and v_heli > v_ship > 0 and d1 > d2 > 0 and h > 0
            and down <= 0 and radius > abs(down)):
        raise ValueError('要求直升机快于北航舰船、d1>d2>0、高度有效且斜距大于初始高度')
    transverse = radius * abs(math.sin(angle_ship))
    if transverse + 1e-12 * radius < abs(down):
        raise ValueError('初始高度、斜距和三维夹角不相容')
    offset_e = math.sqrt(max(0., (transverse - abs(down)) * (transverse + abs(down))))
    ship_n = north - radius * math.cos(angle_ship)
    ship_e = east - math.copysign(offset_e, angle_ship)
    heli_speed, ship_speed = (speed * 1852 / 3600 for speed in (v_heli, v_ship))
    delta_n = ship_n - d1 - north
    distance_sq = delta_n**2 + (ship_e - east)**2 + (h + down)**2
    factor = (heli_speed - ship_speed) * (heli_speed + ship_speed)
    projection = ship_speed * delta_n
    root = math.sqrt(projection**2 + factor * distance_sq)
    arrival = ((projection + root) / factor if projection >= 0
               else distance_sq / (root - projection))
    target_n = ship_n + ship_speed * arrival - d1
    if target_n < ship_n or arrival == 0:
        raise ValueError('给定条件的 A1 不在舰船未来航路上，或第一段长度为零')
    start = Waypoint('A_0', 0., *a0)
    turn = Waypoint('A_1', arrival, target_n, ship_e, -h)
    closing_time = (d1 - d2) / (heli_speed - ship_speed)
    end = Waypoint('A_2', arrival + closing_time,
                   target_n + heli_speed * closing_time, ship_e, -h)
    return [start, *_sample_segment(start, turn, delta_wayPoint),
            *_sample_segment(turn, end, delta_wayPoint)]
