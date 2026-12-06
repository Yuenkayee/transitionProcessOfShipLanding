import csv
import tempfile
import unittest
from pathlib import Path

from ship_landing.simulation.transition_memory import track_memory


class MemoryTrialTest(unittest.TestCase):
    def test_partial_process_data_and_full_sample(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "日志").mkdir()
            (root / "meminfo").write_text(
                "MemTotal: 8388608 kB\nMemAvailable: 6291456 kB\nSwapTotal: 1048576 kB\nSwapFree: 524288 kB\n"
            )
            (root / "123").mkdir()
            (root / "123/status").write_text("Name: MATLAB\nVmRSS: 1048576 kB\n")
            logs = []
            with track_memory(root, 2, lambda: ([123, 456], 2), logs.append, proc=root):
                (root / "456").mkdir()
                (root / "456/status").write_text("VmRSS: 524288 kB\n")
            with (root / "日志/内存采样.csv").open(encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(rows[0]["可读主进程数"], "1")
            self.assertEqual(rows[0]["全部参测 MATLAB 主进程 RSS 合计（GiB）"], "")
            self.assertEqual(rows[-1]["采样阶段"], "结束")
            self.assertEqual(rows[-1]["主机已用（GiB）"], "2.000")
            self.assertEqual(rows[-1]["交换区已用（GiB）"], "0.500")
            self.assertEqual(rows[-1]["全部参测 MATLAB 主进程 RSS 合计（GiB）"], "1.500")
            self.assertIn("采样最高并行架次 2", logs[-1])
