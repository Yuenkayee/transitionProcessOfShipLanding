"""在不改变制导律、控制器、扰动或滤波器的情况下诊断内环速度响应。"""
import argparse
import csv
import math
from pathlib import Path

from ..adapters.heli_bridge import reference_from_csv, run_interface
from ..algorithms.guidance import ConstantSpeedCommand, L1TrajectoryTracker, net_acceleration
from ..guidance_demo import _panel
from ..load_replay import COMMAND, POSITION, VELOCITY, _read, _vector


DT = .02
ONSET = 2.
RAW = ('raw_n_m_s', 'raw_e_m_s', 'raw_d_m_s')


def _write(path, columns, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def prepare(source, output):
    closed = _read(source/'case_01/formal.csv')
    initial = closed[0]
    velocity = _vector(initial, COMMAND)
    for case in range(1, 6):
        folder = output/f'case_{case:02d}'
        folder.mkdir(parents=True, exist_ok=True)
        _write(folder/'tracking.csv', ('time_s', *POSITION, *VELOCITY),
               [(0., *_vector(initial, POSITION), *velocity)])
        if case == 5:
            commands = [(row['time_s'], *_vector(row, COMMAND)) for row in closed if row['time_s'] <= 5.]
        else:
            commands = [(index*DT, *(value + float(axis == case-2 and index*DT >= ONSET)
                                     for axis, value in enumerate(velocity))) for index in range(1501)]
        _write(folder/'command.csv', ('time_s', *COMMAND), commands)
    (output/'source.txt').write_text(str(source.resolve())+'\n', encoding='utf-8')


def _time_check(rows, reference):
    if len(rows) != len(reference) or any(abs(row['time_s']-ref['time_s']) > 1e-8
                                           for row, ref in zip(rows, reference)):
        raise ValueError('诊断序列时间轴不一致')
    if not all(math.isfinite(value) for row in rows for value in row.values()):
        raise ValueError('诊断序列存在非有限值')


def _figure(path, title, legend, panels):
    styles = ('stroke="#223f70" stroke-dasharray="6 4" stroke-width="2"',
              'stroke="#c85916" stroke-width="2"', 'stroke="#00876c" stroke-width="2"')
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="970" height="810" viewBox="0 0 970 810">',
           '<rect width="970" height="810" fill="white"/><g font-family="sans-serif" font-size="14">',
           f'<text x="60" y="35" font-size="21">{title}</text>',
           f'<text x="60" y="66">{legend}</text>']
    for index, (label, series) in enumerate(panels):
        svg.extend(_panel(series, (95, 115 + 230*index, 800, 148), '时间 (s)', label, styles=styles))
    path.write_text('\n'.join([*svg, '</g></svg>']), encoding='utf-8')


def _steps(output, responses, internals):
    metrics, trace, panels = [], [], []
    for axis, label in enumerate(('N', 'E', 'D')):
        case = axis + 1
        curve = []
        for base, step, base_internal, step_internal in zip(responses[0], responses[case],
                                                              internals[0], internals[case]):
            time = step['time_s']
            change = tuple(step[key]-base[key] for key in VELOCITY)
            raw = step_internal[RAW[axis]]-base_internal[RAW[axis]]
            if time < ONSET and max(math.hypot(*change), abs(raw)) > 1e-6:
                raise ValueError('阶跃前两次试验的响应不一致，无法扣除扰动')
            others = [value for index, value in enumerate(change) if index != axis]
            curve.append((time, float(time >= ONSET), raw, change[axis], math.hypot(*others)))
            trace.append((label, time, raw, *change))
        after = [row for row in curve if row[0] >= ONSET]
        def first(column, level):
            return next((time-ONSET for time, *values in after if values[column-1] >= level), None)
        tail = [row[3] for row in after if row[0] >= after[-1][0]-2.]
        metrics.append((label, first(2, .5), first(3, .5), first(3, .9), after[25][3], after[50][3],
                        after[100][3], max(row[3] for row in after), sum(tail)/len(tail),
                        min(tail), max(tail), max(row[4] for row in after)))
        panels.append((f'{label} 轴增量（% 指令阶跃）', [[(row[0], 100*row[col]) for row in curve if row[0] <= 12.]
                                                    for col in (1, 2, 3)]))
    _write(output/'step_metrics.csv', ('axis', 'raw_t50_s', 'port_t50_s', 'port_t90_s', 'at_0p5s_m_s',
           'at_1s_m_s', 'at_2s_m_s', 'peak_m_s', 'last_2s_mean_m_s', 'last_2s_min_m_s', 'last_2s_max_m_s',
           'peak_other_axes_norm_m_s'), metrics)
    _write(output/'step_deltas.csv', ('axis', 'time_s', 'same_axis_raw_m_s', 'delta_n', 'delta_e', 'delta_d'), trace)
    _figure(output/'steps.svg', '配平附近的单轴速度阶跃：2 s 时增加 1 m/s，扣除恒指令对照',
            '蓝虚线：指令增量　橙：反馈变换输出　绿：制导端实测速度', panels)


def _lag_control(reference, initial, tau, constant_speed):
    position, velocity = _vector(initial, POSITION), _vector(initial, VELOCITY)
    command = _vector(initial, COMMAND)
    generator = ConstantSpeedCommand(command) if constant_speed else None
    tracker = L1TrajectoryTracker(reference)
    decay = math.exp(-DT/tau) if tau else 0.
    for index in range(9001):
        load = tracker.step(position, velocity)
        distance = math.dist(position, reference[-1][2:])
        if position[2] > 0:
            return ('below_sea', index*DT, distance)
        if tracker.rp_idx >= len(reference)-1 and distance <= 2.:
            return ('reached', index*DT, distance)
        acceleration = net_acceleration(load)
        next_command = (generator.advance(acceleration, DT) if generator else
                        tuple(value + DT*rate for value, rate in zip(command, acceleration)))
        # 恒速正式闭环在本区间保持 command；历史质点对照采用右端指令。
        held_command = command if generator else next_command
        position = tuple(origin + target*DT + (speed-target)*tau*(1-decay)
                         for origin, target, speed in zip(position, held_command, velocity))
        velocity = (tuple(target + (speed-target)*decay for target, speed in zip(held_command, velocity))
                    if tau else next_command)
        command = next_command
    return ('timeout', 180., distance)


def report(source, output):
    responses, internals = [], []
    for case in range(1, 6):
        folder = output/f'case_{case:02d}'
        commands, response, internal = (_read(folder/name) for name in ('command.csv','response.csv','internal.csv'))
        _time_check(response, commands)
        _time_check(internal, commands)
        for cmd, row in zip(commands, response):
            sent = tuple(row[key]*1852/3600 for key in ('cmd_n_kn','cmd_e_kn','cmd_d_kn'))
            if math.dist(sent, _vector(cmd, COMMAND)) > 1e-8:
                raise ValueError('模型端口输入与指定指令不一致')
        responses.append(response)
        internals.append(internal)
    _steps(output, responses, internals)
    hold = responses[0]
    start_velocity = tuple(hold[0][key]*1852/3600 for key in ('cmd_n_kn', 'cmd_e_kn', 'cmd_d_kn'))
    _write(output/'hold_metrics.csv', ('axis','mean_error_m_s','rms_error_m_s','max_abs_error_m_s'),
           ((axis, sum(errors)/len(errors), math.sqrt(sum(value**2 for value in errors)/len(errors)),
             max(map(abs, errors))) for axis, errors in
            ((key, [row[key]-target for row in hold]) for key,target in zip(VELOCITY,start_velocity))))
    lag_rows, event_rows, growth_rows = [], [], []
    constant_speed = run_interface(source)['command_law'] == 'constant_speed_direction'
    for case in range(1, 4):
        folder = source/f'case_{case:02d}'
        full = _read(folder/'formal.csv')
        ref = reference_from_csv(folder/'route.csv')
        for tau in (0., 1.):
            lag_rows.append((case, tau, *_lag_control(ref, full[0], tau, constant_speed)))
        tracker = L1TrajectoryTracker(ref)
        mismatch, discretization = 0., 0.
        initial_command = _vector(full[0], COMMAND)
        start_sq = math.hypot(*initial_command)**2
        generator = ConstantSpeedCommand(initial_command) if constant_speed else None
        previous = None
        for row in full:
            position, velocity = _vector(row, POSITION), _vector(row, VELOCITY)
            command = _vector(row, COMMAND)
            load = tracker.step(position, velocity)
            if math.dist(load, _vector(row, ('load_n_g','load_e_g','load_d_g'))) > 1e-8:
                raise ValueError('独立复算的 L1 与闭环日志不一致')
            if row['time_s'] > 5. or position[2] > 0:
                break
            if previous is not None:
                last_time, last_command, last_velocity, last_accel = previous
                dt = row['time_s']-last_time
                predicted = (generator.advance(last_accel, dt) if generator else
                             tuple(speed + dt*rate for speed, rate in zip(last_command, last_accel)))
                if math.dist(predicted, command) > 1e-8:
                    raise ValueError('记录的速度指令与上一周期制导量复算结果不符')
                if not generator:
                    mismatch += 2*dt*sum((cmd-measured)*rate for cmd,measured,rate in
                                         zip(last_command,last_velocity,last_accel))
                    discretization += dt**2*math.hypot(*last_accel)**2
            delta_sq = math.hypot(*command)**2-start_sq
            if not math.isclose(delta_sq, mismatch+discretization, abs_tol=1e-7, rel_tol=1e-10):
                raise ValueError('指令速率平方变化与测得的跟踪误差项不一致')
            growth_rows.append((case,row['time_s'],delta_sq,None if generator else mismatch,
                                None if generator else discretization))
            previous = row['time_s'], command, velocity, net_acceleration(load)
            event_rows.append((case, row['time_s'], -position[2], row['cmd_d_m_s'], row['vd_m_s'],
                               math.hypot(*_vector(row, COMMAND)), math.hypot(*velocity),
                               math.hypot(*net_acceleration(load)), math.dist(position, tracker.reference_point)))
    _write(output/'kinematic_controls.csv', ('case','velocity_lag_s','event','time_s','distance_to_end_m'), lag_rows)
    _write(output/'before_sea.csv', ('case','time_s','height_m','cmd_d_m_s','feedback_d_m_s',
           'cmd_speed_m_s','feedback_speed_m_s','accel_norm_m_s2','actual_L1_m'), event_rows)
    _write(output/'command_growth.csv', ('case','time_s','cmd_speed_squared_increase','mismatch_term','euler_term'),
           growth_rows)
    closed = _read(source/'case_01/formal.csv')[:len(responses[4])]
    _time_check(responses[4], closed)
    max_vel_diff = max(math.dist(_vector(row, VELOCITY), _vector(orig, VELOCITY))
                       for row, orig in zip(responses[4],closed))
    print(f'闭环指令回灌与原闭环反馈最大速度差：{max_vel_diff:.6g} m/s')
    if max_vel_diff > 1e-4:
        raise ValueError('指令回灌未复现闭环速度，不能拿内部信号解释闭环')
    stop = next((row['time_s'] for row in closed if row['down_m'] > 0), closed[-1]['time_s'])
    valid = [idx for idx,row in enumerate(closed) if row['time_s'] <= stop]
    budget = []
    for idx in valid:
        row, internal = closed[idx], internals[4][idx]
        if math.hypot(*_vector(row,COMMAND))*3600/1852 <= math.sqrt(10):
            raise ValueError('低速切换分支不适用正常缩放关系')
        body_error = math.dist(_vector(internal,('du','dv','dw')), _vector(internal,('ref_du','ref_dv','ref_dw')))
        bound = body_error * (1852/3600)*3.333/0.514444
        raw_d = internal['raw_d_m_s']
        budget.append((row['time_s'], row['cmd_d_m_s'], raw_d, row['vd_m_s'], body_error, bound,
                       raw_d-bound, raw_d+bound, math.degrees(internal['dphi']), math.degrees(internal['dtheta'])))
    _write(output/'frame_budget.csv',('time_s','cmd_d_m_s','raw_d_m_s','feedback_d_m_s','body_error_norm_m_s',
           'max_port_error_from_body_m_s','perfect_body_d_lower_m_s','perfect_body_d_upper_m_s',
           'roll_delta_deg','pitch_delta_deg'), budget)
    panels = []
    for axis, label in enumerate(('北','东','地')):
        keys = (COMMAND[axis], RAW[axis], VELOCITY[axis])
        panels.append((f'{label}向速度 (m/s)', [[(rows[idx]['time_s'], rows[idx][key]) for idx in valid]
                                           for rows,key in zip((closed,internals[4],responses[4]),keys)]))
    _figure(output/'failure.svg', '第一架次：闭环初段的指令与速度响应',
            '蓝虚线：闭环指令　橙：反馈变换输出　绿：制导端实测速度', panels)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['prepare', 'report'])
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.action == 'prepare':
        prepare(args.source, args.output)
    else:
        report(args.source, args.output)
