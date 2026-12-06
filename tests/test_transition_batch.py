import itertools
import unittest

from ship_landing.simulation.transition_batch import LEVELS, NOMINAL, make_plan


class TransitionPlanTest(unittest.TestCase):
    def test_formal_pairing_and_shared_nominal_runs(self):
        jobs = make_plan()
        self.assertEqual(len({c["id"] for c in jobs}), 1488)
        common = [c for c in jobs if c["main"] and c["special"]]
        self.assertEqual(len(common), 24)
        self.assertEqual({c["seed"] for c in common}, {5102, 5105, 5108, 5111})
        for wind, method in itertools.product((12, 15), "ABC"):
            main = [c for c in jobs if c["wind"] == wind and c["method"] == method and c["main"]]
            special = [c for c in jobs if c["wind"] == wind and c["method"] == method and c["special"]]
            self.assertEqual(len(main), 144)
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
        self.assertEqual(len(trial), 12)
        self.assertTrue(all(full[c["id"]] == c for c in trial))
        self.assertEqual(
            {(c["wind"], c["method"], c["radius"]) for c in trial},
            set(itertools.product((12, 15), "ABC", (250, 300))),
        )
