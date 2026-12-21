import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from benchmarks.joint_coupon import run
from benchmarks.rebuild_dac import _sha
from benchmarks.service_panel import _bottom_pattern
from benchmarks.shop_panel import candidate
from benchmarks.cover_demo import synthetic_console as _synthetic
from tripo_prod.panel_rebuild import build_stages, fit
from tripo_prod.pattern_fit import review_csv
from tripo_prod.service_joint import add_joint
from tripo_prod.shop_review import read_part


class JointCouponTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        parameters = candidate(fit(_synthetic()))
        panels, _, stages = build_stages(parameters, bonded_lap=True)
        hardware, cls.joints = add_joint(parameters, panels, stages)
        cls.parts = {name: panels[name] for name in ("upper", "base")}
        cls.parts.update({name: hardware[name] for name in ("lug_1", "side_1", "bottom_1")})

    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.source = Path(temp.name)
        self.out = self.source/"coupon"
        (self.source/"finished").mkdir()
        for name, part in self.parts.items():
            part.exportStep(str(self.source/"finished"/f"{name}.step"))
        self.record_hashes()

    def record_hashes(self):
        hashes = {f"finished/{p.name}":_sha(p) for p in (self.source/"finished").glob("*.step")}
        (self.source/"checks.json").write_text(json.dumps(dict(sha256=hashes)), encoding="utf8")

    def test_blank_sheet_is_not_nominal_evidence(self):
        report = _bottom_pattern(self.source, self.joints)
        self.assertEqual(len(report["sites"]), 4)
        self.assertAlmostEqual(report["min_margin_mm"], .4)
        self.assertEqual(report["input_sha256"], _sha(self.source/"bottom_nominal.csv"))
        with self.assertRaises(ValueError):
            review_csv(self.source/"bottom_inspection.csv", list(report["sites"]), 0.)

    def test_registered_cut_and_contacts(self):
        report = run(self.source, self.out)
        self.assertEqual(json.loads((self.out/"checks.json").read_bytes()), report)
        self.assertEqual((report["solid_count"], report["pair_count"], report["contacts"]), (5, 10, 7))
        self.assertFalse(report["ready_for_production"])
        for name, part in self.parts.items():
            path = f"finished/{name}.step"
            if name in ("base", "upper"):
                shape = read_part(self.out/path)
                self.assertLess(shape.Volume(), part.Volume())
                self.assertAlmostEqual(shape.BoundingBox().xmin, self.parts["lug_1"].BoundingBox().xmin-6)
                self.assertAlmostEqual(shape.BoundingBox().ymin, self.parts["lug_1"].BoundingBox().ymin-6)
            else:
                self.assertEqual(_sha(self.source/path), _sha(self.out/path))
        with self.assertRaises(FileExistsError):
            run(self.source, self.out)

    def test_reject_changed_file_then_detect_interference(self):
        shifted = self.parts["bottom_1"].translate((.15, 0, 0))
        shifted.exportStep(str(self.source/"finished"/"bottom_1.step"))
        with self.assertRaisesRegex(ValueError, "hash"):
            run(self.source, self.out)
        self.record_hashes()
        with self.assertRaisesRegex(ValueError, "lug_1/bottom_1"):
            run(self.source, self.out)
        self.assertFalse((self.out/"checks.json").exists())
