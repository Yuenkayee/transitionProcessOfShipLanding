"""从理想内环实际使用的中点过载离线积分速度，比较正式内环的同期响应。"""
import argparse
import csv
import math
from pathlib import Path

from .adapters.heli_bridge import run_interface
from .algorithms.guidance import net_acceleration
from .guidance_demo import main as simulate_ideal_cases
from .guidance_demo import _panel


def _read(path):
    with path.open(encoding='utf-8') as stream:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]


def _vector(row, keys):
    return tuple(row[key] for key in keys)


VELOCITY = ('vn_m_s', 've_m_s', 'vd_m_s')
COMMAND = ('cmd_n_m_s', 'cmd_e_m_s', 'cmd_d_m_s')
POSITION = ('north_m', 'east_m', 'down_m')


def prepare(root):
    simulate_ideal_cases(root, save_midpoints=True)
    for case in range(1, 4):
        folder = root / f'case_{case:02d}'
        ideal = _read(folder / 'tracking.csv')
        loads = _read(folder / 'midpoint_load.csv')
        if len(loads) != len(ideal)-1:
            raise ValueError('理想过载记录不完整')
        velocity = _vector(ideal[0], VELOCITY)
        max_error = 0.
        with (folder / 'command.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_s', *COMMAND])
            writer.writerow([ideal[0]['time_s'], *velocity])
            for interval, start, end in zip(loads, ideal, ideal[1:]):
                if abs(interval['start_s']-start['time_s']) > 1e-10 or abs(interval['end_s']-end['time_s']) > 1e-10:
                    raise ValueError('理想过载时间戳不连续')
                acceleration = net_acceleration(_vector(interval, ('load_n_g', 'load_e_g', 'load_d_g')))
                dt = interval['end_s'] - interval['start_s']
                velocity = tuple(value + rate*dt for value, rate in zip(velocity, acceleration))
                writer.writerow([end['time_s'], *velocity])
                max_error = max(max_error, math.dist(velocity, _vector(end, VELOCITY)))
        if max_error > 1e-8:
            raise ValueError(f'理想过载积分与基线速度不一致：{max_error} m/s')
        print(f'{folder.name}: 积分指令与理想速度最大差 {max_error:.3g} m/s')


def _plot(path, case, ideal, actual, rms, final, crossing):
    styles = ('stroke="#174f89" stroke-width="2.5" stroke-dasharray="7 4"',
              'stroke="#c04c14" stroke-width="2"')
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="780" viewBox="0 0 1100 780">',
           '<rect width="1100" height="780" fill="white"/><g font-family="sans-serif" font-size="14">',
           f'<text x="55" y="40" font-size="24">架次 {case:02d}　|　理想过载积分指令回放</text>',
           '<text x="55" y="71" fill="#174f89">蓝虚线：理想内环轨迹</text>',
           '<text x="310" y="71" fill="#c04c14">橙实线：正式模型响应（不回送制导）</text>',
           f'<text x="700" y="71">同期位置 RMS：{rms:.1f} m　末时刻差：{final:.1f} m</text>']
    series = (ideal, actual)
    svg.extend(_panel([[(row['east_m'], row['north_m']) for row in rows] for rows in series],
                      (85, 130, 455, 355), '东 E (m)', '北 N (m) · 等比例', equal=True, styles=styles))
    svg.extend(_panel([[(row['time_s'], -row['down_m']) for row in rows] for rows in series],
                      (665, 130, 370, 355), '时间 (s)', '海面高度 −D (m)', styles=styles))
    svg.extend(_panel([[(row['time_s'], -row['down_m']) for row in rows if row['time_s'] <= 5.] for rows in series],
                      (85, 586, 950, 105), '时间 (s)', '前 5 s 高度放大 (m)', styles=styles))
    if crossing is not None:
        svg.append(f'<text x="55" y="760">正式模型于 {crossing:.2f} s 首次低于海平面；之后仅为数值延拓。</text>')
    path.write_text('\n'.join([*svg, '</g></svg>']), encoding='utf-8')


def _plot_startup(path, case, commands, actual):
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="920" height="830" viewBox="0 0 920 830">',
           '<rect width="920" height="830" fill="white"/><g font-family="sans-serif" font-size="14">',
           f'<text x="60" y="36" font-size="23">架次 {case:02d}　|　起始 5 s 的 NED 速度</text>',
           '<text x="60" y="68" fill="#174f89">蓝虚线：回放指令</text>',
           '<text x="290" y="68" fill="#c04c14">橙实线：正式模型端口反馈</text>']
    styles = ('stroke="#174f89" stroke-width="2.5" stroke-dasharray="7 4"',
              'stroke="#c04c14" stroke-width="2"')
    for index, (cmd_key, vel_key, label) in enumerate(zip(COMMAND, VELOCITY, ('北向 N', '东向 E', '地向 D'))):
        series = [[(row['time_s'], row[key]) for row in rows if row['time_s'] <= 5.]
                  for rows, key in ((commands, cmd_key), (actual, vel_key))]
        svg.extend(_panel(series, (85, 118+235*index, 770, 150), '时间 (s)', f'{label} (m/s)', styles=styles))
    path.write_text('\n'.join([*svg, '</g></svg>']), encoding='utf-8')


def report(root):
    result = []
    initial_gain = run_interface(root)['initial_feedback_gain']
    for case in range(1, 4):
        folder = root / f'case_{case:02d}'
        ideal = _read(folder / 'tracking.csv')
        commands = _read(folder / 'command.csv')
        actual = _read(folder / 'response.csv')
        if not len(ideal) == len(actual) == len(commands):
            raise ValueError(f'架次 {case} 记录长度不一致')
        if (math.dist(_vector(actual[0], POSITION), _vector(ideal[0], POSITION)) > 1e-6 or
                math.dist(_vector(actual[0], VELOCITY), tuple(v*initial_gain for v in _vector(ideal[0], VELOCITY))) > 1e-6):
            raise ValueError(f'架次 {case} 起始条件不一致')
        position_errors, velocity_errors = [], []
        for baseline, command, observed in zip(ideal, commands, actual):
            if not all(math.isfinite(value) for value in observed.values()):
                raise ValueError(f'架次 {case} 模型输出非有限值')
            if max(abs(row['time_s']-baseline['time_s']) for row in (command, observed)) > 1e-8:
                raise ValueError('回放日志时间不对齐')
            sent = tuple(observed[key]*1852/3600 for key in ('cmd_n_kn', 'cmd_e_kn', 'cmd_d_kn'))
            if math.dist(sent, _vector(command, COMMAND)) > 1e-8:
                raise ValueError(f"架次 {case} 在 {observed['time_s']} s 的模型端口指令与离线指令不符")
            position_errors.append(math.dist(_vector(baseline, POSITION), _vector(observed, POSITION)))
            velocity_errors.append(math.dist(sent, _vector(observed, VELOCITY)))
        rms = math.sqrt(sum(error**2 for error in position_errors)/len(position_errors))
        speed_rms = math.sqrt(sum(error**2 for error in velocity_errors)/len(velocity_errors))
        crossing = next((row['time_s'] for row in actual if row['down_m'] > 0), None)
        above_sea = [error for row, error in zip(actual, position_errors)
                     if crossing is None or row['time_s'] < crossing]
        above_rms = math.sqrt(sum(error**2 for error in above_sea)/len(above_sea))
        result.append((case, actual[-1]['time_s'], rms, max(position_errors), position_errors[-1],
                       speed_rms, crossing, above_rms))
        _plot(folder/'replay.svg', case, ideal, actual, rms, position_errors[-1], crossing)
        _plot_startup(folder/'startup.svg', case, commands, actual)
        print(f'{folder.name}: 同期位置 RMS={rms:.2f} m，末时刻差={position_errors[-1]:.2f} m')
    with (root/'replay_summary.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['case', 'duration_s', 'position_rms_m', 'position_max_m', 'position_final_m',
                         'velocity_tracking_rms_m_s', 'first_below_sea_s', 'position_rms_before_first_below_sea_m'])
        writer.writerows(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('prepare', 'report'))
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    if args.action == 'prepare':
        prepare(args.root)
    else:
        report(args.root)
