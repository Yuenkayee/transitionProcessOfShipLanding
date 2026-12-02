"""比较同一架次的 Python 理想质点与 Simulink 正式模型输出。"""
import csv
import math
import shutil
import sys
from pathlib import Path

from .adapters.heli_bridge import reference_from_csv, run_interface
from .guidance_demo import _panel, _path_distances
from .simulation.closed_loop import Sample


def _samples(path, fixed_speed=None):
    samples = []
    with path.open(encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            if fixed_speed is not None:
                speed = math.hypot(*(float(row[key]) for key in ('cmd_n_m_s', 'cmd_e_m_s', 'cmd_d_m_s')))
                if not math.isclose(speed, fixed_speed, rel_tol=1e-12, abs_tol=1e-12):
                    raise ValueError(f"{path}: {row['time_s']} s 指令速率偏离初速")
            samples.append(Sample(float(row['time_s']), tuple(float(row[key]) for key in ('north_m', 'east_m', 'down_m')),
                                  tuple(float(row[key]) for key in ('vn_m_s', 've_m_s', 'vd_m_s')),
                                  tuple(float(row[key]) for key in ('load_n_g', 'load_e_g', 'load_d_g')),
                                  int(row['rp_idx']), float(row['rp_prop'])))
    return samples


def _metrics(reference, samples):
    errors = list(_path_distances(reference, samples))
    endpoint = reference[-1][2:]
    end_distance = math.dist(endpoint, samples[-1].position)
    reached = end_distance <= 2. and samples[-1].rp_idx >= len(reference)-1
    if not reached and samples[-1].time_s < 180.-1e-8:
        raise ValueError('仿真提前截断，不能作为超时结果')
    crossing = next((i for i, sample in enumerate(samples) if sample.position[2] > 0), len(samples))
    above_rms = math.sqrt(sum(e*e for e in errors[:crossing])/crossing) if crossing else None
    return (reached, samples[-1].time_s, math.sqrt(sum(error**2 for error in errors)/len(errors)),
            max(errors), end_distance, min(math.dist(endpoint, sample.position) for sample in samples),
            samples[crossing].time_s if crossing < len(samples) else None, above_rms)


def main(root, output):
    rows = []
    interface = run_interface(output)
    initial_gain = interface['initial_feedback_gain']
    for case in range(1, 4):
        name = f'case_{case:02d}'
        folder = output/name
        ideal_folder = root/'runs'/'guidance_demo'/name
        shutil.copyfile(ideal_folder/'route.csv', folder/'route.csv')
        shutil.copyfile(ideal_folder/'tracking.csv', folder/'ideal.csv')
        reference = reference_from_csv(folder/'route.csv')
        ideal = _samples(folder/'ideal.csv')
        fixed_speed = math.hypot(*ideal[0].velocity) if interface['command_law'] == 'constant_speed_direction' else None
        formal = _samples(folder/'formal.csv', fixed_speed)
        if (math.dist(tuple(v * initial_gain for v in ideal[0].velocity), formal[0].velocity) > 1e-6
                or math.dist(ideal[0].position, formal[0].position) > 1e-6):
            raise ValueError(f'{name}: 初态与模型正常分支速度增益不符')
        for model, samples in [('ideal', ideal), ('formal', formal)]:
            rows.append((case, model, *_metrics(reference, samples)))
        print(name, rows[-2:], flush=True)
        reached, crossing = rows[-1][2], rows[-1][-2]
        status = '正式模型进入终点球' if reached else '正式模型 180 s 超时，未进入终点球'
        if crossing is not None:
            status += f'；绿线绘至 {crossing:.2f} s 首次低于海平面。'
        with (folder/'route.csv').open(encoding='utf-8') as stream:
            raw = [tuple(float(row[key]) for key in ('time_s', 'north_m', 'east_m', 'down_m'))
                   for row in csv.DictReader(stream) if row['stage'] == 'planned']
        curves = [raw, [(sample.time_s, *sample.position) for sample in ideal],
                  [point[1:] for point in reference], [(sample.time_s, *sample.position) for sample in formal
                                                       if crossing is None or sample.time_s <= crossing]]
        svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="820" viewBox="0 0 1000 820">',
               '<rect width="1000" height="820" fill="white"/>',
               '<g font-size="13" font-family="sans-serif">',
               f'<text x="45" y="32" font-size="21">架次 {case}　|　相同制导、不同内环</text>',
               '<text x="45" y="66" fill="#666">灰点线：原始规划</text>',
               '<text x="255" y="66" fill="#174f89">蓝虚线：预处理参考</text>',
               '<text x="480" y="66" fill="#cf571a">橙线：理想内环</text>',
               '<text x="720" y="66" fill="#008465">绿线：正式 Simulink 模型</text>']
        svg.extend(_panel([[(east, north) for _, north, east, _ in curve] for curve in curves],
                          (72, 120, 480, 340), '东 E (m)', '北 N (m) · 等比例', equal=True))
        svg.extend(_panel([[(time, -down) for time, _, _, down in curve] for curve in curves],
                          (650, 120, 300, 340), '时间 (s)', '高度 −D (m)'))
        svg.append(f'<text x="70" y="535">{status}</text>')
        svg.extend(_panel([[(time, -down) for time, _, _, down in curve if time <= 5.] for curve in curves],
                          (72, 595, 878, 160), '时间 (s)', '起始 5 s 放大 · 高度 −D (m)'))
        (folder/'comparison.svg').write_text('\n'.join([*svg, '</g></svg>']), encoding='utf-8')
    with (output/'summary.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['case', 'model', 'reached', 'time_s', 'path_rms_m', 'path_max_m', 'endpoint_distance_m',
                         'closest_endpoint_m', 'first_below_sea_s', 'path_rms_before_first_below_sea_m'])
        writer.writerows(rows)


if __name__ == '__main__':
    main(Path(sys.argv[1]), Path(sys.argv[2]))
