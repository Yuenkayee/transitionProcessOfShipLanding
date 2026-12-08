import itertools
import unittest

from ship_landing.simulation.transition_batch import (
    FIGURE_BEARINGS,
    LEVELS,
    MEMORY_TRIAL_SEEDS,
    NOMINAL,
    make_plan,
)


class TransitionPlanTest(unittest.TestCase):
    def test_memory_trial_assigns_two_distinct_formal_cases_to_each_session(self):
        jobs = make_plan(trial=True, trial_seeds=MEMORY_TRIAL_SEEDS)
        formal = {c["id"]: c for c in make_plan()}
        self.assertEqual(len({c["id"] for c in jobs}), 48)
        self.assertTrue(all(formal[c["id"]] == c for c in jobs))
        for index in range(24):
            first, second = jobs[index::24]
            self.assertEqual((first["radius"], second["radius"]), (300, 250))
            for key in ("wind", "method", "seed"):
                self.assertEqual(first[key], second[key])
        self.assertEqual(
            {(c["wind"], c["method"], c["seed"]) for c in jobs},
            set(itertools.product((12, 15), "ABCD", MEMORY_TRIAL_SEEDS)),
        )

    def test_formal_pairing_and_shared_nominal_runs(self):
        jobs = make_plan()
        self.assertEqual(len({c["id"] for c in jobs}), 8608)
        common = [c for c in jobs if c["main"] and c["special"]]
        self.assertEqual(len(common), 32)
        self.assertEqual({c["seed"] for c in common}, {5102, 5105, 5108, 5111})
        for wind, method in itertools.product((12, 15), "ABCD"):
            main = [c for c in jobs if c["wind"] == wind and c["method"] == method and c["main"]]
            special = [c for c in jobs if c["wind"] == wind and c["method"] == method and c["special"]]
            self.assertEqual(len(main), 864)
            self.assertEqual(len(special), 108)
            for seed in range(5101, 5113):
                g = [c for c in special if c["seed"] == seed]
                self.assertEqual(len(g), 9)
                for key, levels in LEVELS.items():
                    other_nominal = [c for c in g if all(c[k] == v for k, v in NOMINAL.items() if k != key)]
                    self.assertEqual({c[key] for c in other_nominal}, {NOMINAL[key], *levels})

    def test_trial_uses_same_case_ids_and_conditions(self):
        trial = make_plan(trial=True)
        full = {c["id"]: c for c in make_plan()}
        self.assertEqual(len(trial), 32)
        stern = [c for c in trial if c["bearing"] == 201.690958 and c["offsetAngle"] == -60]
        self.assertEqual({(c["wind"], c["method"]) for c in stern}, set(itertools.product((12, 15), "ABCD")))
        self.assertEqual(len({(c["bearing"], c["offsetAngle"], c["radius"], c["entryRange"]) for c in trial}), 4)
        self.assertTrue(all(full[c["id"]] == c for c in trial))
        self.assertEqual(
            {(c["wind"], c["method"], c["radius"]) for c in trial},
            set(itertools.product((12, 15), "ABCD", (250, 300))),
        )

    def test_coverage_and_near_geometry_pairs(self):
        jobs = make_plan()
        angles = {c["bearing"] for c in jobs if c["main"]}
        self.assertEqual(len(angles), 24)
        for b in FIGURE_BEARINGS:
            self.assertIn(b, angles)
            self.assertEqual(sum(b < a < b + 30 for a in angles), 1)
        near = [c for c in jobs if c["geometry"]]
        self.assertEqual(len(near), 864)
        self.assertTrue(all(c["entryRange"] == 600 and not c["main"] and not c["special"] for c in near))
        nominal = {(c["wind"], c["bearing"], c["offsetAngle"], c["seed"], c["method"])
                   for c in jobs if c["main"] and c["entryRange"] == 1852}
        for c in near:
            self.assertIn((c["wind"], c["bearing"], c["offsetAngle"], c["seed"], c["method"]), nominal)
