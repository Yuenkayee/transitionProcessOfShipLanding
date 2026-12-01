"""生成固定种子的五组航路及等比例北东平面图（仅用标准库）。"""
import csv
import math
import random
from pathlib import Path

from .algorithms.path_construction import Waypoint, construct_route


def plot(routes, path):
    colors = ['#0072b2', '#d55e00', '#009e73', '#943fa2', '#805500']
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 850 690">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="sans-serif" font-size="14">',
           '<text x="25" y="25" font-size="20">过渡航路 · 北东平面（m）</text>']
    scale = 0.15
    for tick in range(-2000, 2001, 500):
        coord = 350 + scale * tick
        svg.extend([f'<path d="M{coord} 50v600 M50 {coord}h600" stroke="#ddd"/>',
                    f'<text x="{coord}" y="675" text-anchor="middle">{tick}</text>',
                    f'<text x="45" y="{coord}" text-anchor="end">{-tick}</text>'])
    svg += ['<path d="M350 350V50" stroke="#777" stroke-dasharray="5 5"/>',
            '<text x="660" y="60">北 ↑　东 →</text>',
            '<text x="660" y="90">圆点：起点与两段插值点</text>',
            '<text x="660" y="115">方块：A₁　叉号：A₂</text>']
    for case, (angle, points) in enumerate(routes, 1):
        color = colors[case-1]
        coords = [(350 + scale*p.east_m, 350 - scale*p.north_m) for p in points]
        vertices = ' '.join(f'{xx:.3f},{yy:.3f}' for xx, yy in coords)
        svg.append(f'<polyline points="{vertices}" stroke="{color}" fill="none"/>')
        for point, (xx, yy) in zip(points, coords):
            if point.name in ('A_1', 'A_2'):
                continue
            svg.append(f'<circle cx="{xx:.3f}" cy="{yy:.3f}" r="2" fill="{color}"/>')
        xx, yy = next(coord for point, coord in zip(points, coords) if point.name == 'A_1')
        svg.append(f'<rect x="{xx-3}" y="{yy-3}" width="6" height="6" fill="{color}"/>')
        xx, yy = coords[-1]
        svg.append(f'<path d="M{xx-3} {yy-3}l6 6m-6 0l6 -6" stroke="{color}"/>')
        svg.append(f'<text x="660" y="{150+25*case}" fill="{color}">组 {case}：{angle:.3f} rad</text>')
    svg.extend(['<circle cx="350" cy="350" r="4"/>',
                '<text x="660" y="335">黑点：初始船位</text>', '</g></svg>'])
    path.write_text('\n'.join(svg), encoding='utf-8')


def main():
    output = Path('runs/route_demo')
    output.mkdir(parents=True, exist_ok=True)
    rng = random.Random(20261201)
    routes = []
    with (output / 'waypoints.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['case', 'angle_ship_rad', *Waypoint._fields])
        for case in range(1, 6):
            azimuth = rng.uniform(-math.pi, math.pi)
            radius_xy = math.sqrt(1852**2 - 50**2)
            start = (radius_xy * math.cos(azimuth), radius_xy * math.sin(azimuth), -50.)
            angle = math.copysign(math.acos(start[0] / 1852), azimuth)
            points = construct_route(start, 1, angle, delta_wayPoint=50.)
            routes.append((angle, points))
            writer.writerows((case, angle, *point) for point in points)
            turn = next(point for point in points if point.name == 'A_1')
            print(f'{case}: angle={angle:.4f}  A1.N={turn.north_m:.2f}  '
                  f'A2.N={points[-1].north_m:.2f}  points={len(points)}')
    plot(routes, output / 'routes.svg')
    print(output.resolve())


if __name__ == '__main__':
    main()
