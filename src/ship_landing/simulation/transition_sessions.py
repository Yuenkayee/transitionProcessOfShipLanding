"""在 tmux 中创建可交互登录的 MATLAB，按名称连接已共享的会话。"""

import argparse
import fcntl
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
from contextlib import ExitStack, contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BATCH = ROOT / "matlab/interface/batch"
ENGINE_NAMES_ENV = "TRANSITION_ENGINE_NAMES"


def session_names(count):
    return [f"ship_transition_{i:03d}" for i in range(1, count + 1)]


def explicit_engine_names():
    names = os.environ.get(ENGINE_NAMES_ENV, "").split()
    if any(not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name) for name in names):
        raise RuntimeError(f"{ENGINE_NAMES_ENV} 应为用空格分隔的 MATLAB Engine 名称。")
    if len(names) != len(set(names)):
        raise RuntimeError(f"{ENGINE_NAMES_ENV} 中有重复的 MATLAB Engine 名称。")
    return names


def worker_names(count):
    names = explicit_engine_names()
    if not names:
        return session_names(count)
    if len(names) < count:
        raise RuntimeError(f"{ENGINE_NAMES_ENV} 仅列出 {len(names)} 个引擎，当前需要 {count} 个。")
    return names[:count]


def start_sessions(names, licmode):
    from matlab.engine import find_matlab

    existing = set(find_matlab())
    for name in names:
        if subprocess.run(
            ["tmux", "has-session", "-t", "=" + name], capture_output=True, check=False
        ).returncode:
            if name in existing:
                raise RuntimeError(f"已有同名共享引擎 {name}，但没有对应的 tmux 会话。")
            executable = shutil.which(os.environ["MATLAB_BIN"])
            if not executable:
                raise RuntimeError("找不到 MATLAB，请设置 MATLAB_BIN。")
            command = [executable, "-singleCompThread", "-nodisplay"]
            if licmode != "default":
                command += ["-licmode", licmode]
            share = (
                f"matlab.engine.shareEngine('{name}'); "
                f"assert(strcmp(matlab.engine.engineName,'{name}'),'共享名称冲突'); "
                f"disp('共享会话 {name} 已就绪');"
            )
            subprocess.run(
                [
                    "tmux",
                    "new-session",
                    "-d",
                    "-s",
                    name,
                    "-c",
                    str(ROOT),
                    "env",
                    f"TRANSITION_POOL_ROOT={ROOT}",
                    *command,
                    "-r",
                    share,
                ],
                check=True,
            )
        print(f"{name}  进入或检查登录终端：tmux attach -t {name}")
    print("登录成功后等待“共享会话已就绪”，按 Ctrl-b，再按 d，返回外层终端。")


@contextmanager
def reserve(names):
    """跨运行目录协调本用户的所有调度器，连接前一次性取得所需会话。"""
    from matlab.engine import find_matlab

    lock_dir = Path.home() / ".cache/ship-landing/engine-locks"
    lock_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
    with ExitStack() as stack:
        for name in names:
            handle = stack.enter_context((lock_dir / name).open("a"))
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError(f"共享会话 {name} 正由另一个调度任务使用。") from exc
        missing = sorted(set(names) - set(find_matlab()))
        if missing:
            raise RuntimeError("找不到指定的共享引擎：" + "、".join(missing)
                               + f"。可通过 {ENGINE_NAMES_ENV} 指定本次要使用的实际共享名称（以空格分隔）。")
        yield


def connect(name):
    import matlab.engine

    eng = matlab.engine.connect_matlab(name)
    pool_root = eng.getenv("TRANSITION_POOL_ROOT")
    if not pool_root and name in explicit_engine_names():
        return eng
    if pool_root != str(ROOT):
        raise RuntimeError(f"{name} 并非由当前仓库启动，请检查 tmux 所在目录或重建该会话。")
    return eng


def check_products(name):
    eng = connect(name)
    old_path = eng.path()
    try:
        eng.addpath(str(BATCH), nargout=0)
        eng.transition_dependencies(nargout=0)
        print(f"{name} 的模型工具箱和许可证检查通过。", flush=True)
    finally:
        eng.path(old_path, nargout=0)


def detach_batch(action, count, folder):
    """单独创建调度终端，使 SSH 断线后连接、日志和结果汇总仍继续。"""
    name = "ship_batch_" + action
    if not subprocess.run(
        ["tmux", "has-session", "-t", "=" + name], capture_output=True, check=False
    ).returncode:
        raise RuntimeError(f"调度终端 {name} 已存在，请用 tmux attach -t {name} 查看。")
    logs = folder / "日志"
    logs.mkdir(parents=True, exist_ok=True)
    # 已运行的 tmux server 可能保留旧环境。传递本次使用的解释器、库路径及编码。
    keys = ("PYTHONPATH", "LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH", "PYTHONUTF8", "MPLBACKEND", "MATLAB_BIN")
    env = [f"{k}={os.environ[k]}" for k in keys if k in os.environ]
    env.append(f"{ENGINE_NAMES_ENV}={os.environ.get(ENGINE_NAMES_ENV, '')}")
    log_file = logs / "调度终端.log"
    subprocess.run(
        [
            "tmux",
            "new-session",
            "-d",
            "-s",
            name,
            "-c",
            str(ROOT),
            "env",
            *env,
            "bash",
            "-c",
            (
                'set -o pipefail; log=$1; shift; "$@" 2>&1 | tee -a "$log"; '
                'rc=$?; echo "调度结束，退出码 $rc" | tee -a "$log"; exit "$rc"'
            ),
            "调度",
            str(log_file),
            sys.executable,
            "-u",
            "-m",
            "ship_landing.simulation.transition_batch",
            action,
            "--shared",
            "--jobs",
            str(count),
            "--out",
            str(folder),
        ],
        check=True,
    )
    print(f"已提交到 tmux 会话 {name}。调度输出：{log_file}")


def run_shard(name):
    """独立 Engine 客户端。只与预先登录的 MATLAB 连接。"""
    stopping = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    eng = connect(name)
    old_path = eng.path()
    try:
        eng.addpath(str(BATCH), nargout=0)
        if os.environ.get("TRANSITION_SAMPLE_MEMORY") == "1":
            print(f"MATLAB 主进程号 {int(eng.feature('getpid'))}", flush=True)
        future = eng.transition_shared_worker(
            os.getcwd(),
            os.environ["TRANSITION_MODEL"],
            os.environ["TRANSITION_OUTPUT"],
            nargout=0,
            background=True,
        )
        # 每个客户端独立地把 MATLAB 标准输出经管道交给原批次调度器。
        while not future.done():
            if stopping.wait(0.2):
                future.cancel()
                break
        future.result()
    finally:
        eng.path(old_path, nargout=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    start = commands.add_parser("start", help="批量创建登录终端")
    start.add_argument("--licmode", choices=["online", "onlinelicensing", "default"], default="online")
    start.add_argument("--jobs", "-j", type=int, default=2)
    check = commands.add_parser("check", help="检查本机依赖；指定并发数时逐会话检查许可证")
    check.add_argument("--jobs", "-j", type=int)
    commands.add_parser("worker").add_argument("name")
    args = parser.parse_args()
    if args.action == "worker":
        run_shard(args.name)
        return
    if args.jobs is not None and args.jobs < 1:
        parser.error("并发数至少为 1")
    if not shutil.which("tmux"):
        parser.error("找不到 tmux，请先执行 shared deps。")
    if args.action == "start":
        start_sessions(session_names(args.jobs), args.licmode)
    else:
        import matlab.engine

        shared = matlab.engine.find_matlab()
        print("本机 tmux 和 MATLAB Engine 可用。已共享：" + ("、".join(shared) or "暂无"))
        if args.jobs:
            names = worker_names(args.jobs)
            with reserve(names):
                for name in names:
                    check_products(name)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ImportError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
