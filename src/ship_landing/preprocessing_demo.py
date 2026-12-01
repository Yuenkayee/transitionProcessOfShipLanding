"""三个固定水平初始方位的规划与钝化对照。"""
import csv
import math
from pathlib import Path

from .algorithms.path_construction import Waypoint, construct_route
from .algorithms.path_preprocessing import preArrangeTrace


def min_angle(points):
    angles = []
    for left, center, right in zip(points, points[1:], points[2:]):
        incoming = [value-origin for value, origin in zip(left[2:], center[2:])]
        outgoing = [value-origin for value, origin in zip(right[2:], center[2:])]
        cosine = sum(a*b for a, b in zip(incoming, outgoing))/(math.hypot(*incoming)*math.hypot(*outgoing))
        angles.append(math.acos(max(-1., min(1., cosine))))
    return min(angles)


def main():
    folder = Path('runs/preprocessing_demo')
    folder.mkdir(parents=True, exist_ok=True)
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 880 760">',
           '<rect width="100%" height="100%" fill="white"/><g font-family="sans-serif">',
           '<text x="40" y="28" font-size="21">锐角钝化对照 · 北东平面</text>',
           '<text x="615" y="90">虚线：规划　实线：预处理</text>',
           '<text x="615" y="120">等比例　北 ↑　东 →（m）</text>']
    for north in range(-500, 2001, 250):
        level = 560-.25*north
        svg.append(f'<path d="M85 {level}h500" stroke="#ddd"/><text x="77" y="{level}" text-anchor="end">{north}</text>')
    for east in range(-1000, 1001, 250):
        axis = 335+.25*east
        svg.append(f'<path d="M{axis} 60v625" stroke="#ddd"/><text x="{axis}" y="714" text-anchor="middle">{east}</text>')
    with (folder/'waypoints.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['azimuth_deg', 'stage', *Waypoint._fields])
        for index, (degrees, color) in enumerate(zip((-20, 8, 24), ('#0072b2', '#bd4710', '#008564'))):
            azimuth = math.radians(degrees)
            radius_xy = math.sqrt(1852**2-50**2)
            start = (radius_xy*math.cos(azimuth), radius_xy*math.sin(azimuth), -50.)
            planned = construct_route(start, 1., math.copysign(math.acos(start[0]/1852), degrees))
            processed, count = preArrangeTrace(planned, 300., None, .5, len(planned))
            before, after = min_angle(planned), min_angle(processed)
            assert before < .5 < after and count == len(processed)
            assert planned[0] == processed[0] and planned[-1][2:] == processed[-1][2:]
            assert all(point.time_s < following.time_s for point, following in zip(processed, processed[1:]))
            for stage, route in [('processed', processed), ('planned', planned)]:
                writer.writerows((degrees, stage, *point) for point in route)
                coords = ' '.join(f'{335+.25*point.east_m:.3f},{560-.25*point.north_m:.3f}' for point in route)
                style = 'stroke-width="1.8" opacity="0.68"' if stage == 'processed' else 'stroke-dasharray="7 5" stroke-width="2.5"'
                svg.append(f'<polyline points="{coords}" stroke="{color}" {style} fill="none"/>')
            svg.append(f'<text x="615" y="{175+32*index}" fill="{color}">初始方位 {degrees}°</text>')
            print(f'{degrees:+}°: {before:.3f} → {after:.3f} rad; {len(planned)} → {count} points')
    svg.append('</g></svg>')
    (folder/'routes.svg').write_text('\n'.join(svg), encoding='utf-8')


if __name__ == '__main__':
    main()
