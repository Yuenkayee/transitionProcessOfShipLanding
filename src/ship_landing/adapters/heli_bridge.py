"""一次架次一个 Python 进程；通过本地标准流为 Simulink 提供采样制导。"""
import csv
import math
import sys
from pathlib import Path

from ..algorithms.guidance import GRAVITY, L1TrajectoryTracker
from ..algorithms.path_construction import Waypoint


def reference_from_csv(path):
    with path.open(encoding='utf-8') as stream:
        return [Waypoint(row['name'], *(float(row[key]) for key in Waypoint._fields[1:]))
                for row in csv.DictReader(stream) if row['stage'] == 'reference']


def serve(case, output):
    reference = reference_from_csv(case / 'route.csv')
    tracker = L1TrajectoryTracker(reference)
    with (case / 'tracking.csv').open(encoding='utf-8') as stream:
        initial = next(csv.DictReader(stream))
    command = tuple(float(initial[key]) for key in ('vn_m_s', 've_m_s', 'vd_m_s'))
    acceleration = (0., 0., 0.)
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
                if last_time is not None and time < last_time:
                    raise ValueError('正式模型时间倒退')
                interval = 0. if last_time is None else time - last_time
                command = tuple(speed + rate*interval for speed, rate in zip(command, acceleration))
                position, velocity = (north, east, down), (vel_n, vel_e, vel_d)
                load = tracker.step(position, velocity)
                acceleration = (load[0]*GRAVITY, load[1]*GRAVITY, (load[2]+1.)*GRAVITY)
                reached = tracker.rp_idx >= len(reference)-1 and math.dist(position, reference[-1][2:]) <= 2.
                writer.writerow((time, *position, *velocity, *command, *load, tracker.rp_idx, tracker.rp_prop, int(reached)))
                response = (*command, int(reached))
                last_time = time
            print(*response, flush=True)


if __name__ == '__main__':
    serve(Path(sys.argv[1]), Path(sys.argv[2]))
