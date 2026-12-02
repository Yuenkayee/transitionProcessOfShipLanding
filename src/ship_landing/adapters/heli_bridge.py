"""一次架次一个 Python 进程；通过本地标准流为 Simulink 提供采样制导。"""
import csv
import json
import math
import sys
from pathlib import Path

from ..algorithms.guidance import ConstantSpeedCommand, L1TrajectoryTracker, net_acceleration
from ..algorithms.path_construction import Waypoint


def run_interface(folder):
    """旧运行以端口初速初始化输出低通，使用分量欧拉积分。"""
    path = folder / 'interface.json'
    if path.exists():
        return json.loads(path.read_text(encoding='utf-8'))
    return {'command_law': 'component_euler', 'initial_feedback_gain': 1.}


def reference_from_csv(path):
    with path.open(encoding='utf-8') as stream:
        return [Waypoint(row['name'], *(float(row[key]) for key in Waypoint._fields[1:]))
                for row in csv.DictReader(stream) if row['stage'] == 'reference']


def serve(case, output, sample_time):
    reference = reference_from_csv(case / 'route.csv')
    tracker = L1TrajectoryTracker(reference)
    with (case / 'tracking.csv').open(encoding='utf-8') as stream:
        initial = next(csv.DictReader(stream))
    generator = ConstantSpeedCommand(tuple(float(initial[key]) for key in ('vn_m_s', 've_m_s', 'vd_m_s')))
    last_time = None
    response = None
    with output.open('w', newline='', encoding='utf-8', buffering=1) as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', 'north_m', 'east_m', 'down_m', 'vn_m_s', 've_m_s', 'vd_m_s',
                         'cmd_n_m_s', 'cmd_e_m_s', 'cmd_d_m_s', 'load_n_g', 'load_e_g', 'load_d_g',
                         'rp_idx', 'rp_prop', 'reached'])
        for line in sys.stdin:
            time, north, east, down, vel_n, vel_e, vel_d = map(float, line.split())
            if time != last_time:
                if last_time is not None and not math.isclose(time - last_time, sample_time, abs_tol=1e-10):
                    raise ValueError('正式模型制导采样间隔异常')
                command = generator.velocity
                position, velocity = (north, east, down), (vel_n, vel_e, vel_d)
                load = tracker.step(position, velocity)
                reached = tracker.rp_idx >= len(reference)-1 and math.dist(position, reference[-1][2:]) <= 2.
                writer.writerow((time, *position, *velocity, *command, *load, tracker.rp_idx, tracker.rp_prop, int(reached)))
                # Simulink 在下一采样时刻施加该指令，终点判断则立即生效。
                response = (*generator.advance(net_acceleration(load), sample_time), int(reached))
                last_time = time
            print(*response, flush=True)


if __name__ == '__main__':
    serve(Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]))
