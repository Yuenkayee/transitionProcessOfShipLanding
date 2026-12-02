"""三个可复现的规划、预处理、L1 跟踪和理想内环反馈算例。"""
import csv
import math
from pathlib import Path

from .algorithms.path_construction import Waypoint, construct_route
from .algorithms.path_preprocessing import preArrangeTrace
from .simulation.closed_loop import simulate_ideal


def _panel(series, box, xlabel, ylabel, equal=False, styles=None):
    left, top, width, height = box
    coords = [pair for curve in series for pair in curve]
    horizontal, vertical = zip(*coords)
    center_x = (min(horizontal) + max(horizontal)) / 2
    center_y = (min(vertical) + max(vertical)) / 2
    scale_x = width / (1.12 * max(max(horizontal) - min(horizontal), 1.))
    scale_y = height / (1.12 * max(max(vertical) - min(vertical), 10.))
    if equal:
        scale_x = scale_y = min(scale_x, scale_y)
    svg = []
    for index in range(5):
        fraction = index / 4
        axis_x, axis_y = left + fraction * width, top + fraction * height
        label_x = center_x + (fraction - .5) * width / scale_x
        label_y = center_y - (fraction - .5) * height / scale_y
        svg.extend([f'<path d="M{axis_x} {top}v{height} M{left} {axis_y}h{width}" stroke="#dee3e8"/>',
                    f'<text x="{axis_x}" y="{top+height+20}" text-anchor="middle">{label_x:.0f}</text>',
                    f'<text x="{left-8}" y="{axis_y+4}" text-anchor="end">{label_y:.0f}</text>'])
    styles = styles or ['stroke="#959ba3" stroke-dasharray="2 4" stroke-width="2"',
              'stroke="#cf571a" stroke-width="2.5"', 'stroke="#174f89" stroke-dasharray="7 5" stroke-width="1.7"',
              'stroke="#008465" stroke-width="2.1"']
    for curve, style in zip(series, styles):
        vertices = ' '.join(f'{left+width/2+(east-center_x)*scale_x:.2f},{top+height/2-(north-center_y)*scale_y:.2f}'
                            for east, north in curve)
        svg.append(f'<polyline points="{vertices}" {style} fill="none"/>')
    svg.extend([f'<text x="{left}" y="{top-11}">{ylabel}</text>',
                f'<text x="{left+width/2}" y="{top+height+41}" text-anchor="middle">{xlabel}</text>'])
    return svg


def _plot(path, degrees, altitude, raw, reference, samples, reached):
    curves = [[(point.time_s, *point[2:]) for point in raw],
              [(sample.time_s, *sample.position) for sample in samples],
              [(point.time_s, *point[2:]) for point in reference]]
    status = '进入 2 m 终点球' if reached else '超时，未到达'
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1000 540">',
           '<rect width="100%" height="100%" fill="white"/><g font-family="sans-serif" font-size="13">',
           f'<text x="45" y="32" font-size="21">理想内环闭环跟踪　|　方位 {degrees}°　初高 {altitude} m</text>',
           '<text x="45" y="63" fill="#666">灰点线：原始规划</text>',
           '<text x="250" y="63" fill="#174f89">蓝虚线：预处理后参考</text>',
           '<text x="480" y="63" fill="#cf571a">橙实线：闭环积分轨迹</text>',
           f'<text x="760" y="63">{status}</text>']
    svg.extend(_panel([[(east, north) for _, north, east, _ in curve] for curve in curves],
                      (70, 115, 490, 350), '东 E (m)', '北 N (m) · 等比例', equal=True))
    svg.extend(_panel([[(time, -down) for time, _, _, down in curve] for curve in curves],
                      (650, 115, 305, 350), '架次时间 (s)', '海面高度 −D (m)'))
    path.write_text('\n'.join([*svg, '</g></svg>']), encoding='utf-8')


def _path_distances(reference, samples):
    segments = []
    for start, end in zip(reference, reference[1:]):
        direction = tuple(target-origin for origin, target in zip(start[2:], end[2:]))
        segments.append((start[2:], direction, sum(value**2 for value in direction)))
    for sample in samples:
        best = math.inf
        for (north, east, down), (dn, de, dd), length_sq in segments:
            rel_n, rel_e, rel_d = sample.position[0]-north, sample.position[1]-east, sample.position[2]-down
            prop = max(0., min(1., (rel_n*dn + rel_e*de + rel_d*dd)/length_sq))
            best = min(best, (rel_n-prop*dn)**2 + (rel_e-prop*de)**2 + (rel_d-prop*dd)**2)
        yield math.sqrt(best)


def main(root=Path('runs/guidance_demo'), *, save_midpoints=False):
    root.mkdir(parents=True, exist_ok=True)
    summaries = []
    for case, (degrees, altitude) in enumerate(((-20, 50), (8, 75), (24, 100)), 1):
        folder = root / f'case_{case:02d}'
        folder.mkdir(exist_ok=True)
        radius_xy = math.sqrt(1852**2 - altitude**2)
        azimuth = math.radians(degrees)
        start = (radius_xy*math.cos(azimuth), radius_xy*math.sin(azimuth), -altitude)
        raw = construct_route(start, 1., math.copysign(math.acos(start[0]/1852), degrees))
        reference, _ = preArrangeTrace(raw)
        first, second = reference[:2]
        velocity = tuple((end-origin)/(second.time_s-first.time_s) for origin, end in zip(first[2:], second[2:]))
        initial_position = (start[0], start[1]+12., start[2]-3.)
        if save_midpoints:
            with (folder/'midpoint_load.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['start_s', 'end_s', 'load_n_g', 'load_e_g', 'load_d_g'])
                samples, reached = simulate_ideal(reference, initial_position, velocity,
                    record_midpoint=lambda start_s, end_s, load: writer.writerow((start_s, end_s, *load)))
        else:
            samples, reached = simulate_ideal(reference, initial_position, velocity)
        errors = list(_path_distances(reference, samples))
        with (folder/'route.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(['stage', *Waypoint._fields])
            for stage, points in [('planned', raw), ('reference', reference)]:
                writer.writerows((stage, *point) for point in points)
        with (folder/'tracking.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_s', 'north_m', 'east_m', 'down_m', 'vn_m_s', 've_m_s', 'vd_m_s',
                             'load_n_g', 'load_e_g', 'load_d_g', 'rp_idx', 'rp_prop', 'path_error_m'])
            writer.writerows((sample.time_s, *sample.position, *sample.velocity, *sample.load_ned,
                              sample.rp_idx, sample.rp_prop, error) for sample, error in zip(samples, errors))
        _plot(folder/'tracking.svg', degrees, altitude, raw, reference, samples, reached)
        rms = math.sqrt(sum(error**2 for error in errors)/len(errors))
        final_distance = math.dist(samples[-1].position, reference[-1][2:])
        summaries.append((case, degrees, altitude, reached, samples[-1].time_s, rms, max(errors), final_distance))
        print(f'{folder}: reached={reached}, RMS={rms:.2f} m, end={final_distance:.2f} m')
    with (root/'summary.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['case', 'azimuth_deg', 'initial_height_m', 'reached', 'time_s',
                         'path_rms_m', 'path_max_m', 'endpoint_distance_m'])
        writer.writerows(summaries)
    if not all(row[3] for row in summaries):
        raise SystemExit('有架次未进入终点球，详情见 summary.csv')


if __name__ == '__main__':
    main()
