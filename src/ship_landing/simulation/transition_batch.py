"""论文过渡段批次的工况生成、分片执行及断点续跑。"""

import argparse
import csv
import datetime as dt
import fcntl
import gzip
import hashlib
import itertools
import json
import os
import random
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
FIGURE_BEARINGS = tuple(range(0, 360, 30))
GEOMETRY_SEEDS = (5102, 5105, 5108)
BEARING_SEED = 20261207
MEMORY_TRIAL_SEEDS = (5102, 5105, 5108)
METHODS = "ABCD"
METHOD_DESCRIPTIONS = {
    "A": "六类候选，末弧时长严格大于4秒，解析制导",
    "B": "六类候选，原规划，解析制导",
    "C": "与B相同的规划，离散航路点与三维L1制导",
    "D": "四类含直线段的候选，原规划，解析制导",
}
NOMINAL = {"radius": 300, "speed": 100, "ship": 30, "distance": 150}
LEVELS = {"radius": (250, 400), "speed": (90, 110), "ship": (20, 35), "distance": (130, 180)}
LABELS = {
    "id": "算例编号",
    "method": "方法",
    "wind": "来流速度（米/秒）",
    "seed": "扰动编号",
    "bearing": "入场方位（度）",
    "entryRange": "入场水平距离（米）",
    "offsetAngle": "航迹偏角（度）",
    "height": "入场高度（米）",
    "down": "地向速度（米/秒）",
    "radius": "最小半径（米）",
    "speed": "机速（节）",
    "ship": "舰速（节）",
    "distance": "捕获纵距（米）",
    "main": "主试验",
    "special": "参数专项",
    "geometry": "近距几何专项",
}


def make_plan(trial=False, *, trial_seeds=None):
    cases = {}
    # 正方位等距网格用于航迹图，每个扇区另取一个可复现的均匀随机内点。
    rng = random.Random(BEARING_SEED)
    sampled = [(b * 1_000_000 + rng.randrange(1, 30_000_000)) / 1_000_000 for b in FIGURE_BEARINGS]
    bearings = sorted((*FIGURE_BEARINGS, *sampled))

    def add(wind, seed, bearing, angle, height, down, method, params, batch, entry_range=1852):
        c = dict(
            wind=wind,
            seed=seed,
            bearing=bearing,
            entryRange=entry_range,
            offsetAngle=angle,
            height=height,
            down=down,
            method=method,
            **params,
        )
        key = tuple(c.values())
        if key not in cases:
            cases[key] = dict(c, id=f"{len(cases) + 1:04d}", main=False, special=False, geometry=False)
        cases[key][batch] = True

    seeds = range(5101, 5113)
    entries = [(50, 0.0), (75, 0.75), (100, 1.5)]
    for wind, bearing, angle, seed, method in itertools.product(
        (12, 15), bearings, (-60, 0, 60), seeds, METHODS
    ):
        h, vd = entries[(seed - 5101) % 3]
        add(wind, seed, bearing, angle, h, vd, method, NOMINAL, "main")
    settings = [NOMINAL] + [dict(NOMINAL, **{k: v}) for k, levels in LEVELS.items() for v in levels]
    for params, wind, seed, method in itertools.product(settings, (12, 15), seeds, METHODS):
        add(wind, seed, 90, 0, 75, 0.75, method, params, "special")
    for wind, bearing, angle, seed, method in itertools.product(
        (12, 15), FIGURE_BEARINGS, (-60, 0, 60), GEOMETRY_SEEDS, METHODS
    ):
        add(wind, seed, bearing, angle, 75, 0.75, method, NOMINAL, "geometry", entry_range=600)
    jobs = list(cases.values())
    if trial:
        seeds = trial_seeds or (5102,)
        subset = []
        for c in jobs:
            if c["seed"] not in seeds:
                continue
            parameter_case = (c["special"] and c["radius"] in (250, 300)
                              and all(c[k] == NOMINAL[k] for k in ("speed", "ship", "distance")))
            new_geometry = (c["geometry"] and c["bearing"] == 60 and c["offsetAngle"] == 0) or (
                c["main"] and c["bearing"] == sampled[6] and c["offsetAngle"] == -60
            )
            if parameter_case or (trial_seeds is None and new_geometry):
                subset.append(c)
        return subset
    return jobs


def save_json(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf8")
    tmp.replace(path)


def fingerprint():
    digest = hashlib.sha256()
    paths = [
        ROOT / "matlab/model/inner_loop/simu/Close_Loop_transition.slx",
        ROOT / "external/code/inner_loop/datas/landingParam.mat",
    ]
    for parent in [
        "matlab/interface",
        "external/code/inner_loop/model",
        "external/code/inner_loop/algorithm",
    ]:
        paths.extend(sorted((ROOT / parent).rglob("*.m")))
    for path in paths:
        if path.name in ("transition_dependencies.m", "transition_shared_worker.m"):
            continue
        digest.update(str(path.relative_to(ROOT)).encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def archive_status(folder, c):
    f = folder / "架次" / (c["id"] + ".mat")
    receipt = f.with_suffix(".json")
    if not f.is_file() or not receipt.is_file():
        return None
    try:
        r = json.loads(receipt.read_text())
        if r["字节数"] == f.stat().st_size and r["摘要"] == hashlib.sha256(f.read_bytes()).hexdigest():
            return r["状态"]
    except (KeyError, OSError, ValueError):
        return None
    return None


def run(folder, jobs, mode, count, matlab, shared=False, monitor_memory=False):
    manifest = folder / "运行计划.json"
    plan = {"模式": mode, "方法定义": METHOD_DESCRIPTIONS, "模型与程序摘要": fingerprint(), "算例": jobs}
    if manifest.exists() and json.loads(manifest.read_text()) != plan:
        raise ValueError("输出目录已有不同的运行计划或模型版本，请使用新的输出目录")
    save_json(manifest, plan)
    with (folder / "试验清单.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(LABELS.values())
        for c in jobs:
            writer.writerow([int(c[k]) if isinstance(c[k], bool) else c[k] for k in LABELS])
    for sub in ("架次", "日志"):
        (folder / sub).mkdir(exist_ok=True)
    pending = [c for c in jobs if archive_status(folder, c) in (None, "无效")]
    done = len(jobs) - len(pending)
    lock = threading.RLock()
    processes = set()
    cancel = threading.Event()
    matlab_pids = {}
    active = set()

    def memory_snapshot():
        with lock:
            return tuple(matlab_pids.values()), len(active)

    def log(message):
        with lock:
            line = f"{dt.datetime.now():%F %T}  {message}"
            print(line, flush=True)
            with (folder / "日志/进度.log").open("a", encoding="utf8") as f:
                print(line, file=f)

    def worker(index, tasks, work):
        nonlocal done
        dest = work / f"{index:03d}"
        dest.mkdir()
        # Simulink may autosave a dirty model next to the SLX. Each process
        # gets its own SLX and retains the original callback directory layout.
        model_rel = Path("matlab/model/inner_loop/simu/Close_Loop_transition.slx")
        local_model = dest / model_rel
        local_model.parent.mkdir(parents=True)
        shutil.copyfile(ROOT / model_rel, local_model)
        (dest / "matlab/interface").symlink_to(ROOT / "matlab/interface", target_is_directory=True)
        (dest / "external").symlink_to(ROOT / "external", target_is_directory=True)
        save_json(dest / "任务.json", tasks)
        environment = dict(
            os.environ,
            TRANSITION_REPO=str(ROOT),
            TRANSITION_MODEL=str(local_model),
            TRANSITION_OUTPUT=str(folder),
            OMP_NUM_THREADS="1",
            OPENBLAS_NUM_THREADS="1",
            MKL_NUM_THREADS="1",
        )
        if monitor_memory:
            environment["TRANSITION_SAMPLE_MEMORY"] = "1"
        expr = "addpath(fullfile(getenv('TRANSITION_REPO'),'matlab','interface','batch')); transition_worker('任务.json',getenv('TRANSITION_OUTPUT'))"
        raw_log = folder / "日志" / f"进程{index:03d}_{time.time_ns()}.log.gz"
        with gzip.open(raw_log, "wt", encoding="utf8", compresslevel=3) as archive:
            with lock:
                if cancel.is_set():
                    return
                if shared:
                    name = names[index - 1]
                    log(f"分片 {index} 连接共享会话 {name}")
                    command = [
                        sys.executable,
                        "-u",
                        "-m",
                        "ship_landing.simulation.transition_sessions",
                        "worker",
                        name,
                    ]
                else:
                    command = [matlab, "-singleCompThread", "-batch", expr]
                proc = subprocess.Popen(
                    command,
                    cwd=dest,
                    env=environment,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    errors="replace",
                    start_new_session=True,
                )
                processes.add(proc)
            try:
                for line in proc.stdout:
                    archive.write(line)
                    if line.startswith(("开始算例 ", "完成算例 ")):
                        archive.flush()
                    if monitor_memory and line.startswith("MATLAB 主进程号 "):
                        with lock:
                            matlab_pids[index] = int(line.split()[-1])
                    elif line.startswith("开始算例 "):
                        if monitor_memory:
                            with lock:
                                active.add(index)
                        log(f"进程 {index}  {line.strip()}")
                    elif line.startswith("完成算例 "):
                        if monitor_memory:
                            with lock:
                                active.discard(index)
                        _, ident, status = line.strip().split(maxsplit=2)
                        mat = folder / "架次" / (ident + ".mat")
                        save_json(
                            mat.with_suffix(".json"),
                            {
                                "状态": status,
                                "字节数": mat.stat().st_size,
                                "摘要": hashlib.sha256(mat.read_bytes()).hexdigest(),
                            },
                        )
                        with lock:
                            done += 1
                            log(f"进度 {done}/{len(jobs)}  算例 {ident}  {status}")
                rc = proc.wait()
                if rc:
                    log(f"进程 {index} 退出码 {rc}，详情见 {raw_log.name}")
                return rc
            finally:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait()
                with lock:
                    processes.discard(proc)
                    active.discard(index)

    count = min(count, len(pending))
    failed_workers = 0
    log(f"{mode}，计划 {len(jobs)} 个，已归档 {done} 个，本次并发 {count}，目录 {folder}")
    if count:
        lease = nullcontext()
        if shared:
            from ship_landing.simulation.transition_sessions import (
                reserve,
                worker_names,
            )

            names = worker_names(count)
            lease = reserve(names)
        memory = nullcontext()
        if monitor_memory:
            from ship_landing.simulation.transition_memory import track_memory

            memory = track_memory(folder, count, memory_snapshot, log)
        with (
            lease,
            memory,
            tempfile.TemporaryDirectory(prefix="计算缓存-", dir=folder) as tmp,
            ThreadPoolExecutor(count) as pool,
        ):
            futures = [pool.submit(worker, i + 1, pending[i::count], Path(tmp)) for i in range(count)]
            try:
                for future in futures:
                    if future.result():
                        failed_workers += 1
            except BaseException:
                cancel.set()
                with lock:
                    for proc in processes:
                        if proc.poll() is None:
                            os.killpg(proc.pid, signal.SIGTERM)
                raise
    from ship_landing.analysis.transition_report import report

    invalid = report(folder, jobs, mode)
    log(f"图表已生成，无效或缺失算例 {invalid} 个，异常退出进程 {failed_workers} 个。")
    return int(bool(invalid or failed_workers))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("trial", "trial48", "run", "report"))
    parser.add_argument(
        "--jobs", "-j", type=int, help="并发 MATLAB 进程数"
    )
    parser.add_argument("--out", type=Path, help="运行目录，指定已有目录可续跑")
    parser.add_argument("--shared", action="store_true", help="连接已登录的 tmux 共享会话")
    parser.add_argument("--detach", action="store_true", help="在独立 tmux 调度终端运行共享会话批次")
    args = parser.parse_args()
    memory_trial = args.action == "trial48"
    if memory_trial and not args.shared:
        parser.error("48 架次内存预测试使用 shared trial48 入口")
    if args.jobs is None:
        args.jobs = 2 if args.shared else min(4, os.cpu_count() or 1)
        if memory_trial:
            args.jobs = 24
    if args.jobs < 1:
        parser.error("并发数至少为1")
    if args.action == "report" and not args.out:
        parser.error("重新生成图表需要 --out 指定运行目录")
    mode = {"trial": "试运行", "trial48": "48架次内存预测试"}.get(args.action, "正式测试")
    folder = (args.out or ROOT / "runs/transition" / f"{mode}_{dt.datetime.now():%Y%m%d_%H%M%S}").resolve()
    if args.detach:
        if not args.shared or args.action == "report":
            parser.error("--detach 适用于共享会话的试运行和正式测试")
        from ship_landing.simulation.transition_sessions import detach_batch

        try:
            detach_batch(args.action, args.jobs, folder)
        except (RuntimeError, OSError, subprocess.CalledProcessError) as exc:
            parser.exit(1, f"{exc}\n")
        return 0
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / ".运行锁").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("该目录已有任务正在执行")
        if args.action == "report":
            from ship_landing.analysis.transition_report import report

            plan = json.loads((folder / "运行计划.json").read_text())
            # 历史三方法清单在离线重绘时继续沿用原字母含义。
            methods = METHODS if "方法定义" in plan else "ABC"
            return int(report(folder, plan["算例"], plan["模式"], methods) > 0)
        matlab = shutil.which(os.environ.get("MATLAB_BIN", "matlab"))
        if not args.shared and not matlab:
            parser.error("找不到 MATLAB，请执行 deps 或设置 MATLAB_BIN")

        def stop(signum, frame):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, stop)
        try:
            seeds = MEMORY_TRIAL_SEEDS if memory_trial else None
            jobs = make_plan(args.action in ("trial", "trial48"), trial_seeds=seeds)
            return run(folder, jobs, mode, args.jobs, matlab, args.shared, monitor_memory=memory_trial)
        except RuntimeError as exc:
            parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
