"""Selection gates must not trade a failed requirement for a low price."""
from itertools import permutations
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from benchmarks.selection_suite import scenarios
from tripo_prod.design_selection import SelectionBrief, compare_designs, rank


def _row(cost, volume, margin, *failed, settings="0.2"):
    return dict(metrics=dict(cost=cost, target_volume_ml=volume, support=dict(worst_mm=margin),
                             settings={"layer_height":settings}), rejected=list(failed))


class SelectionTests(unittest.TestCase):
    def setUp(self):
        self.brief = next(scenarios())[2]

    def test_order_independent_and_non_dominated(self):
        options = dict(light=_row(12,5,60), wide=_row(14,7,91), inferior=_row(15,7,80),
                       cheap=_row(1,1,0,"support"))
        for order in permutations(options):
            result = rank({k:options[k] for k in order}, self.brief)
            self.assertEqual(result["recommended"], "light")
            self.assertEqual(result["frontier"], ["light","wide"])
            self.assertFalse(result["ready_for_production"])

    def test_preference_cannot_override_constraints(self):
        options = dict(a=_row(13,10,55), b=_row(15,6,41), c=_row(12,20,100,"target_x"))
        self.brief.objective = "support_margin"
        self.assertEqual(rank(options,self.brief)["recommended"], "a")
        self.brief.objective = "target_volume"
        self.assertEqual(rank(options,self.brief)["recommended"], "b")

    def test_empty_and_incomplete_never_win(self):
        with TemporaryDirectory() as tmp:
            p=Path(tmp)
            (p/"design_plan.json").write_text("{}")
            report=compare_designs(dict(a=p,b=p/"missing"), self.brief)
            self.assertIsNone(report["recommended"])
            self.assertFalse(report["frontier"])
            self.assertEqual(report["candidates"]["b"]["rejected"],["evidence"])

    def test_invalid_briefs_and_incomparable_plates(self):
        for changed in (dict(short_joints=1,support=None),dict(shortfall_deg=0),
                        dict(home_max_mm=[1,2]),dict(material_per_kg=float("nan")),
                        dict(support=None,objective="support_margin")):
            with self.assertRaises(ValueError):
                SelectionBrief.model_validate(dict(self.brief.model_dump(),**changed))
        with self.assertRaisesRegex(ValueError,"Re-slice"):
            rank(dict(a=_row(1,2,3),b=_row(2,3,4,settings="0.3")),self.brief)
