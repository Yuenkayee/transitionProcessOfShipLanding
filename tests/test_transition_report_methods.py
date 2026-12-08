import csv
import tempfile
import unittest
from pathlib import Path

from ship_landing.analysis.transition_report import comparisons, geometry_comparisons


class FourMethodComparisonTest(unittest.TestCase):
    def test_failed_plans_count_for_outcomes_but_not_route_differences(self):
        # 同一场景分别覆盖已完成、未捕获、无有效规划和缺测。
        rows = []
        for method, valid, planned, done in (
            ("A", True, True, True),
            ("B", True, True, False),
            ("C", True, False, False),
            ("D", False, False, False),
        ):
            row = dict(method=method, id=method, wind=12, bearing=180, offsetAngle=0, seed=5102,
                       main=True, special=False, geometry=True, 有效=valid, 规划成功=planned,
                       捕获=done, 进入追近=done, 完成=done, 结局="稳定交接" if done else "未完成")
            if planned:
                row.update(曲线族="LSR", 末弧时长=11 if done else 2)
            rows.append(row)

        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            _, pairs = comparisons(rows, folder)
            by_pair = {r["对照"]: r for r in pairs if r["海况"] == "五级海况"}
            self.assertEqual(set(by_pair), {"A−B", "A−C", "A−D", "B−C", "B−D"})
            self.assertEqual(by_pair["A−C"]["仅前者成功"], 1)
            self.assertEqual(by_pair["A−D"]["有效配对数"], 0)
            with (folder / "主试验连续指标配对差.csv").open(encoding="utf-8-sig") as f:
                turn = {r["对照"]: r for r in csv.DictReader(f)
                        if r["海况"] == "五级海况" and r["指标"] == "末弧时长"}
            self.assertEqual(float(turn["A−B"]["配对差中位数"]), 9)
            self.assertEqual(int(turn["A−C"]["有效配对数"]), 0)
            geometry_comparisons(rows, folder)
            with (folder / "近距几何专项候选族与交接计数.csv").open(encoding="utf-8-sig") as f:
                near = {r["对照"]: r for r in csv.DictReader(f)}
            self.assertEqual(int(near["A−B"]["同族"]), 1)
            self.assertEqual(int(near["B−D"]["可判定配对"]), 0)
