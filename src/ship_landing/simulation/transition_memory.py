"""Linux 共享会话预测试的主机和 MATLAB 主进程内存采样。"""

import csv
import datetime as dt
import threading
from contextlib import contextmanager
from pathlib import Path

KIB_PER_GIB = 1024**2


def memory_sample(proc, pids):
    fields = {}
    for line in (proc / "meminfo").read_text().splitlines():
        key, _, value = line.partition(":")
        if key in ("MemTotal", "MemAvailable", "SwapTotal", "SwapFree"):
            fields[key] = int(value.split()[0])
    rss = []
    for pid in pids:
        try:
            for line in (proc / str(pid) / "status").read_text(errors="replace").splitlines():
                if line.startswith("VmRSS:"):
                    rss.append(int(line.split()[1]))
                    break
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    available = fields["MemAvailable"]
    return (
        fields["MemTotal"] - available,
        available,
        fields["SwapTotal"] - fields["SwapFree"],
        len(rss),
        sum(rss),
    )


@contextmanager
def track_memory(folder, expected, snapshot, log, *, proc=Path("/proc"), interval=2):
    """任务分片启动前取基线，完成后取末值。时间序列按批次追加并逐行刷新。"""
    if not (proc / "meminfo").is_file():
        raise RuntimeError("内存预测试需要能读取 /proc/meminfo 的 Linux 主机。")
    stop = threading.Event()
    lowest_available = peak_rss = None
    peak_used = peak_swap = 0
    peak_active = 0
    path = folder / "日志/内存采样.csv"
    error = []
    with path.open("a", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        if not f.tell():
            writer.writerow(
                [
                    "采样时间",
                    "采样阶段",
                    "本次并发数",
                    "执行算例的会话数",
                    "可读主进程数",
                    "主机已用（GiB）",
                    "主机可用（GiB）",
                    "交换区已用（GiB）",
                    "全部参测 MATLAB 主进程 RSS 合计（GiB）",
                ]
            )

        def sample(stage):
            nonlocal lowest_available, peak_rss, peak_active, peak_used, peak_swap
            pids, active = snapshot()
            used, avail, swap, readable, rss = memory_sample(proc, pids)
            lowest_available = avail if lowest_available is None else min(lowest_available, avail)
            peak_used, peak_swap = max(peak_used, used), max(peak_swap, swap)
            peak_active = max(peak_active, active)
            rss_text = ""
            if readable == expected:
                peak_rss = rss if peak_rss is None else max(peak_rss, rss)
                rss_text = f"{rss / KIB_PER_GIB:.3f}"
            writer.writerow(
                [
                    dt.datetime.now().isoformat(timespec="seconds"),
                    stage,
                    expected,
                    active,
                    readable,
                    *(f"{v / KIB_PER_GIB:.3f}" for v in (used, avail, swap)),
                    rss_text,
                ]
            )
            f.flush()

        def poll():
            try:
                while not stop.wait(interval):
                    sample("运行中")
            except (OSError, ValueError, KeyError) as exc:
                error.append(exc)

        sample("开始")
        log(
            f"内存采样已启动，基线可用 {lowest_available / KIB_PER_GIB:.2f} GiB，每 {interval} 秒写入 {path.name}"
        )
        thread = threading.Thread(target=poll, name="内存采样")
        thread.start()
        try:
            yield
        finally:
            stop.set()
            thread.join()
            sample("结束")
            if error:
                log(f"内存采样中断：{error[0]}，峰值仅覆盖已记录时段")
            rss_msg = f"{peak_rss / KIB_PER_GIB:.2f} GiB" if peak_rss is not None else "未取得完整样本"
            log(
                f"内存采样汇总：主机已用峰值 {peak_used / KIB_PER_GIB:.2f} GiB，"
                f"最低可用 {lowest_available / KIB_PER_GIB:.2f} GiB，交换区已用峰值 {peak_swap / KIB_PER_GIB:.2f} GiB，"
                f"{expected} 个 MATLAB 主进程 RSS 合计峰值 {rss_msg}，采样最高并行架次 {peak_active}"
            )
