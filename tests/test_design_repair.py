"""Iterate on actual solids, preserving the inspection, functional brief and failed attempts."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import trimesh

from tripo_prod.design_plan import DesignPlan
from tripo_prod.design_repair import RepairPolicy, repair_plan, _cuts
from tripo_prod.design_studio import inspect_model


def block(lo, hi, mode="cut"):
    return dict(op="feature", mode=mode, part="front",
                geometry=dict(kind="box", min_mm=lo, max_mm=hi))


def policy(*features, attempts=5):
    return RepairPolicy(attempts=attempts, proposals=[
        dict(name=f"fix{i}", when="assembly", reason="Remove overlap", features=[f])
        for i, f in enumerate(features)])


class RepairTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory()
        cls.root = Path(cls.temp.name)
        src = cls.root/"part.stl"
        trimesh.creation.box([50, 30, 10]).export(src)
        cls.scan = cls.root/"inspection"
        info = inspect_model(src, cls.scan, front=[0,0,1], right=[1,0,0], units="mm")
        cls.plan = dict(mesh_sha256=info["mesh_sha256"], title="Two panels", use_case="Keep window",
                        process="display", material="PLA", assumptions=[], keepouts=[],
                        protected=[dict(name="window", owner="front", min_mm=[-5,-5,2], max_mm=[5,5,5])],
                        removals=[dict(part="front",direction=[0,0,1],distance_mm=12,step_mm=1)],
                        operations=[dict(op="parting",part="body",positive="front",negative="rear",z_mm=0),
                                    block([-4,-3,-1],[4,3,1],"add")])
        cls.bad = block([-5,-4,-2],[5,4,6])
        cls.good = block([-5,-4,-2],[5,4,0])

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_roll_back_protected_face_and_rebuild_from_same_parent(self):
        root = self.root/"retry"
        seed = json.dumps(self.plan)
        result = repair_plan(self.scan, self.plan, policy(self.bad,self.good), root)
        self.assertEqual([t["outcome"] for t in result["trials"]], ["assembly","protected","accepted"])
        self.assertEqual(result["trials"][2]["parent"], "trial_00")
        self.assertEqual(json.dumps(self.plan), seed)
        self.assertFalse(result["ready_for_production"])
        self.assertTrue((root/result["accepted"]/"parts/front.stl").is_file())
        for name in ["trial_00","trial_01"]:
            self.assertFalse((root/name/"parts").exists())
        final = json.loads((root/"trial_02/design_plan.json").read_bytes())
        self.assertEqual(final["operations"][-1]["geometry"]["max_mm"], [5,4,0])
        self.assertEqual(final["protected"], self.plan["protected"])
        self.assertEqual(len(final["operations"]), 3)
        with self.assertRaises(FileExistsError):
            repair_plan(self.scan, self.plan, policy(self.good), root)

    def test_attempt_limit_and_no_applicable_action(self):
        run = repair_plan(self.scan, self.plan, policy(self.good, attempts=1), self.root/"limit")
        self.assertEqual(run["status"], "attempt_limit")
        self.assertIsNone(run["accepted"])
        run = repair_plan(self.scan, self.plan, RepairPolicy(), self.root/"no_action")
        self.assertEqual(run["status"], "no_accepted_revision")
        self.assertIsNone(run["accepted"])

    def test_duplicate_edits_are_evaluated_once(self):
        run = repair_plan(self.scan, self.plan, policy(self.bad,self.bad), self.root/"same")
        self.assertIsNone(run["accepted"])
        self.assertEqual(len(run["trials"]), 2)

    def test_policy_cannot_relax_requirements_or_invent_parts(self):
        for extra in [dict(process="display"),dict(clearance_mm=.01),dict(attempts=0),dict(attempts=17)]:
            with self.assertRaises(ValueError):
                RepairPolicy(**extra)
        with self.assertRaises(ValueError):
            policy(block([0,0,0],[1,1,1],"new"))

    def test_grid_avoids_protected_face_or_reports_no_solution(self):
        failure = dict(part="front", bounds_mm=[[-110,-15,0],[110,15,5]], bed_mm=[125,125,125])
        plan = DesignPlan.model_validate(self.plan)
        plan.protected[0].min_mm[0] = -40
        plan.protected[0].max_mm[0] = 40
        cuts = list(_cuts(plan, failure))
        self.assertEqual(len(cuts),1)
        self.assertTrue(cuts[0][0] < -41 and cuts[0][1] > 41)
        plan.protected[0].min_mm[0] = -80
        plan.protected[0].max_mm[0] = 80
        self.assertFalse(list(_cuts(plan, failure)))
