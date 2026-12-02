"""三维 L1 几何跟踪：输入 NED 状态，输出 NED 比力 / g。"""
import math


GRAVITY = 9.81


def _ned(values):
    values = tuple(values)
    if len(values) != 3 or not all(map(math.isfinite, values)):
        raise ValueError('需要三个有限的 NED 分量')
    return values


def _dot(left, right):
    return sum(first * second for first, second in zip(left, right))


def _difference(end, start):
    return tuple(target - origin for target, origin in zip(end, start))


def _advance(start, direction, fraction):
    return tuple(value + fraction * delta for value, delta in zip(start, direction))


def net_acceleration(load_ned):
    """NED 比力/g → NED 净加速度 (m/s²)。"""
    north, east, down = _ned(load_ned)
    return GRAVITY * north, GRAVITY * east, GRAVITY * (down + 1.)


class ConstantSpeedCommand:
    """以首帧速率为设定值，仅积分 NED 速度指令的方向。"""

    def __init__(self, initial_velocity):
        self.velocity = _ned(initial_velocity)
        self.speed = math.hypot(*self.velocity)
        if not 0. < self.speed < math.inf:
            raise ValueError('指令初速必须为有限正数')

    def advance(self, acceleration, dt):
        acceleration = _ned(acceleration)
        if not math.isfinite(dt) or dt < 0.:
            raise ValueError('时间间隔必须为非负有限值')
        direction = tuple(v / self.speed for v in self.velocity)
        tangent = _advance(acceleration, direction, -_dot(direction, acceleration))
        magnitude = math.hypot(*tangent)
        if magnitude and dt:
            angle = magnitude * dt / self.speed
            cosine, sine = math.cos(angle), math.sin(angle)
            rotated = tuple(cosine * u + sine * (a / magnitude)
                            for u, a in zip(direction, tangent))
            length = math.hypot(*rotated)
            self.velocity = tuple(self.speed * (u / length) for u in rotated)
        return self.velocity


class L1TrajectoryTracker:
    """每架次以预处理后的 Waypoint 列表构造一次；rp_idx 对外沿用 MATLAB 的 1 基编号。"""

    def __init__(self, waypoints, L1_distance=60.):
        if not math.isfinite(L1_distance) or L1_distance <= 0:
            raise ValueError('L1_distance 必须为有限正数（米）')
        self._radius = L1_distance
        self._points = tuple(_ned((point.north_m, point.east_m, point.down_m)) for point in waypoints)
        if len(self._points) < 2:
            raise ValueError('至少需要两个航路点')
        directions = tuple(_difference(end, start) for start, end in zip(self._points, self._points[1:]))
        self._directions = directions + directions[-1:]
        self._lengths_sq = tuple(_dot(delta, delta) for delta in self._directions)
        if min(self._lengths_sq) == 0:
            raise ValueError('相邻航路点不可重合')
        self.rp_idx = 1
        self.rp_prop = 0.

    @property
    def reference_point(self):
        index = self.rp_idx - 1
        return _advance(self._points[index], self._directions[index], self.rp_prop)

    def _search(self, position):
        first = self.rp_idx - 1
        last = len(self._points) - 1
        stop = first + 1
        while stop < last and math.dist(position, self._points[stop]) < 1.5 * self._radius:
            stop += 1
        if stop == last and math.dist(position, self._points[last]) <= self._radius:
            stop += 1
        for index in range(first, stop):
            direction = self._directions[index]
            length_sq = self._lengths_sq[index]
            offset = _difference(position, self._points[index])
            projection = _dot(offset, direction) / length_sq
            residual = _advance(offset, direction, -projection)
            chord_sq = self._radius**2 - _dot(residual, residual)
            if chord_sq < -1e-12 * self._radius**2:
                continue
            half_chord = math.sqrt(max(0., chord_sq) / length_sq)
            lower = self.rp_prop if index == first else 0.
            upper = math.inf if index == last else 1.
            for root in (projection - half_chord, projection + half_chord):
                if lower - 1e-12 <= root <= upper + 1e-12:
                    self.rp_idx, self.rp_prop = index + 1, min(upper, max(lower, root))
                    return

        direction = self._directions[first]
        offset = _difference(position, self._points[first])
        projection = _dot(offset, direction) / self._lengths_sq[first]
        upper = self.rp_prop + 0.1
        if projection < self.rp_prop:
            return
        if projection < upper and math.hypot(*_advance(offset, direction, -projection)) > self._radius:
            upper = projection
        if first < last and upper >= 1.:
            self.rp_idx, self.rp_prop = first + 2, 0.
        else:
            self.rp_prop = upper

    def step(self, current_position, current_velocity):
        """推进参考点并返回 (n_N, n_E, n_D)；位置 m，速度 m/s，过载无量纲。"""
        position, velocity = _ned(current_position), _ned(current_velocity)
        speed_sq = _dot(velocity, velocity)
        if speed_sq == 0:
            raise ValueError('零速度下 L1 航向未定义')
        self._search(position)
        sight = _difference(self.reference_point, position)
        distance_sq = _dot(sight, sight)
        lateral = _advance(sight, velocity, -_dot(sight, velocity) / speed_sq)
        if _dot(lateral, lateral) <= 1e-4 * distance_sq:
            return (0., 0., -1.)
        gain = 2 * speed_sq / (GRAVITY * distance_sq)
        return (gain * lateral[0], gain * lateral[1], gain * lateral[2] - 1.)
