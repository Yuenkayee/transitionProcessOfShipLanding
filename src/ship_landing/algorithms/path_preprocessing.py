"""preLoadForL1.m 中 preArrangeTrace 的 NED Waypoint 接口。"""
import math

from .path_construction import Waypoint


def _sub(left, right):
    return tuple(first - second for first, second in zip(left, right))


def _add(left, right):
    return tuple(first + second for first, second in zip(left, right))


def _scale(vector, factor):
    return tuple(value * factor for value in vector)


def _cross(left, right):
    return tuple(left[(axis+1)%3]*right[(axis+2)%3] - left[(axis+2)%3]*right[(axis+1)%3]
                 for axis in range(3))


def _angle(left, right):
    return math.atan2(math.hypot(*_cross(left, right)), sum(first*second for first, second in zip(left, right)))


def _clip(value):
    return min(1., max(-1., value))


def _arc(origin, basis, tangent, sweep, count):
    return [_add(origin, _add(_scale(basis, math.cos(sweep*index/count)),
                              _scale(tangent, math.sin(sweep*index/count))))
            for index in range(1, count+1)]


def _replacement(left, corner, right):
    incoming, reverse = _sub(corner, left), _sub(corner, right)
    left_r, right_r = math.hypot(*incoming), math.hypot(*reverse)
    normal = _cross(incoming, reverse)
    sine = math.hypot(*normal)/(left_r*right_r)
    if sine < 1e-10:
        raise ValueError('共线折返没有唯一的三维转弯平面')
    normal = _scale(normal, 1/math.hypot(*normal))
    cosine = math.sqrt(max(0., 1-sine*sine))
    left_line = left_r + (right_r-left_r*cosine)/sine
    right_line = right_r + (left_r-right_r*cosine)/sine
    mid = math.sqrt(left_line**2 + right_line**2 + 2*left_line*right_line*cosine)
    outer_r = (math.sqrt(2*mid**2-(left_r-right_r)**2)-left_r-right_r)/2

    def sweep(near, far, radius):
        return (math.acos(_clip((far**2+mid**2-near**2)/(2*mid*far)))
                + math.asin(_clip((radius+outer_r)/mid)))

    basis = _cross(incoming, normal)
    origin = _sub(left, basis)
    points = _arc(origin, basis, incoming, sweep(left_line, right_line, right_r), 10)
    radial = _sub(points[-1], origin)
    basis = _scale(radial, -outer_r/math.hypot(*radial))
    origin = _sub(points[-1], basis)
    points.extend(_arc(origin, basis, _cross(normal, basis), -1.5*math.pi, 20))
    radial = _sub(points[-1], origin)
    basis = _scale(radial, -right_r/math.hypot(*radial))
    origin = _sub(points[-1], basis)
    points.extend(_arc(origin, basis, _cross(normal, basis), sweep(right_line, left_line, left_r), 10))
    return points


def preArrangeTrace(pos, R=300., L1_distance=None, intenseAngle=0.5, sizeData=None):
    """接收 construct_route 的点列，返回 (新点列, 点数)。L1_distance 仅作兼容。"""
    points = list(pos)
    if sizeData is not None and sizeData != len(points):
        raise ValueError('sizeData 应等于航路点数')
    if not (math.isfinite(R) and R > 0 and 0 < intenseAngle <= math.pi/2):
        raise ValueError('要求有限正半径和 (0, π/2] 内的锐角阈值')
    if any(not all(map(math.isfinite, point[1:])) for point in points):
        raise ValueError('航路时间与坐标必须有限')
    lengths = [math.dist(left[2:], right[2:]) for left, right in zip(points, points[1:])]
    if any(length == 0 or right.time_s <= left.time_s for length, left, right in zip(lengths, points, points[1:])):
        raise ValueError('相邻航路点不可重合，时间必须递增')
    index = 1
    changes = 0
    while index < len(points)-1:
        center = points[index][2:]

        def angle_at(left, right):
            return _angle(_sub(points[left][2:], center), _sub(points[right][2:], center))

        left, right = index-1, index+1
        if angle_at(left, right) <= intenseAngle:
            while left > 0 and math.dist(points[left][2:], center) <= R:
                left -= 1
            while right < len(points)-2 and math.dist(points[right][2:], center) <= R:
                right += 1
            if angle_at(left, right) <= intenseAngle:
                geometry = _replacement(points[left][2:], center, points[right][2:])
                if math.dist(geometry[-1], points[right][2:]) < 1e-7:
                    geometry.pop()
                changes += 1
                points[left+1:right] = [Waypoint(f'S{changes}_{number}', 0., *coord)
                                        for number, coord in enumerate(geometry, 1)]
                index = left+len(geometry)+1
                continue
        index += 1
    if changes:
        speed = sum(lengths)/(points[-1].time_s-points[0].time_s)
        for index in range(1, len(points)):
            previous, point = points[index-1:index+1]
            points[index] = point._replace(time_s=previous.time_s+math.dist(previous[2:], point[2:])/speed)
    return points, len(points)
