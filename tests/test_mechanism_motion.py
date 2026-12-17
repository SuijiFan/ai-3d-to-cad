"""Regression cases for joint-tree poses and continuous clearance certificates."""

import json
from unittest.mock import patch

import manifold3d as m3d
import numpy as np

from tripo_prod import mechanism_motion as motion


def _joint(name, parent, child, kind="revolute", origin=(0, 0, 0), axis=(0, 0, 1)):
    return dict(name=name, parent=parent, child=child, kind=kind,
                origin_mm=origin, axis=axis, limits=(-720, 720))


def _box(x, y, z, side=1):
    return m3d.Manifold.cube((side,) * 3, center=True).translate((x, y, z))


def test_unordered_chain():
    joints = [_joint("tool", "wrist", "tip", "fixed"),
              _joint("elbow", "arm", "hand", origin=(10, 0, 0)),
              _joint("slide", "hand", "wrist", "prismatic", axis=(2, 0, 0)),
              _joint("shoulder", "base", "arm")]
    pose = motion.transforms(joints, dict(shoulder=90, elbow=-90, slide=3))
    np.testing.assert_allclose(pose["base"], np.eye(4))
    np.testing.assert_allclose(pose["tip"] @ [15, 0, 0, 1], [8, 10, 0, 1])
    np.testing.assert_allclose(pose["tip"], pose["wrist"])


def test_intermediate_collision():
    parts = {"base": _box(-10, 0, 0), "slider": _box(0, 0, 0, .2),
             "stop": _box(22.7, 0, 0, .2)}
    joints = [_joint("slide", "base", "slider", "prismatic", axis=(1, 0, 0))]
    report = motion.audit_motion(parts, joints, [dict(slide=100)], 0.)
    assert not report["passed"]
    hit, = report["failures"]
    assert hit["pair"] == ["slider", "stop"] and hit["gap_mm"] == 0.
    assert abs(hit["values"]["slide"] - 22.7) < .2
    assert hit["values"]["slide"] == hit["fraction"] * 100
    assert report["max_depth"] >= 3


def test_two_revolutions():
    # Endpoints AND midpoint coincide. A full sweep still has nonzero displacement.
    parts = {"base": _box(0, 0, 0), "rotor": _box(10, 0, 0), "stop": _box(0, 10, 0)}
    report = motion.audit_motion(parts, [_joint("spin", "base", "rotor")],
                                 [dict(spin=720)], .1)
    assert not report["passed"]
    assert report["failures"][0]["values"] == {"spin": 90.}


def test_synchronized_siblings():
    parts = {"base": _box(0, 0, -10), "x": _box(-6, 0, 0), "y": _box(0, -10, 0)}
    joints = [_joint("u", "base", "x", "prismatic", axis=(1, 0, 0)),
              _joint("v", "base", "y", "prismatic", axis=(0, 1, 0))]
    report = motion.audit_motion(parts, joints, [dict(u=2, v=4), dict(u=18, v=28)], .1)
    hit, = report["failures"]
    assert hit["segment"] == 2 and hit["pair"] == ["x", "y"]
    assert hit["values"] == dict(u=6, v=10) and hit["gap_mm"] == 0.


def test_close_hinge_and_uncertified_interval():
    def cylinder(height, radius):
        return m3d.Manifold.cylinder(height, radius, radius, 64, center=True)

    bar = m3d.Manifold.cube((280, 12, 10)).translate((0, -6, -5))
    parts = {"pin": cylinder(20, 3), "arm": (bar + cylinder(10, 6)) - cylinder(12, 3.3)}
    joints = [_joint("bend", "pin", "arm")]
    report = motion.audit_motion(parts, joints, [dict(bend=120)], .2)
    json.dumps(report, allow_nan=False)
    assert report["passed"] and report["min_gap_calls"] < 300
    measured = report["closest_sample"]["gap_mm"]
    assert .2 < report["certified_min_gap_mm"] <= measured
    assert .29 < measured <= .30
    with patch.object(motion, "_MAX_DEPTH", 0):
        report = motion.audit_motion(parts, joints, [dict(bend=120)], .2)
    assert not report["passed"] and report["certified_min_gap_mm"] is None
    assert report["failures"][0]["reason"] == "uncertified_interval"


def test_clipped_gap_is_not_a_measurement():
    parts = {"pin": _box(0, 0, 0, 2), "shell": _box(0, 0, 0, 20) - _box(0, 0, 0, 18)}
    joints = [_joint("lift", "shell", "pin", "prismatic")]
    report = motion.audit_motion(parts, joints, [dict(lift=1)], .2)
    assert report["passed"] and report["closest_sample"]["gap_mm"] == 7
    assert report["closest_sample"]["values"] == dict(lift=1)


def test_common_ancestor_and_fixed_contact():
    parts = {"base": _box(0, 0, -50), "arm": _box(50, 0, 0),
             "bracket": _box(50, 1, 0), "slide": _box(50, 0, 1.3)}
    joints = [_joint("turn", "base", "arm"), _joint("mount", "arm", "bracket", "fixed"),
              _joint("lift", "arm", "slide", "prismatic")]
    report = motion.audit_motion(parts, joints, [dict(turn=720, lift=2)], .2)
    assert report["passed"] and report["relative_pairs"] == 5
    assert report["fixed_pairs_skipped"] == 1 and report["intervals_checked"] < 30
    assert abs(report["closest_sample"]["gap_mm"] - .3) < 1e-6


def test_reject_invalid_path():
    parts = {"base": _box(0, 0, 0), "arm": _box(5, 0, 0)}
    j = _joint("turn", "base", "arm")
    for joints, pose in (([j, _joint("loop", "arm", "base", "fixed")], dict(turn=30)),
                         ([j], dict(turn=721)), ([j], {}), ([dict(j, axis=[0]*3)], dict(turn=0))):
        report = motion.audit_motion(parts, joints, [pose], .1)
        assert not report["passed"] and report["failures"]


if __name__ == "__main__":
    test_unordered_chain()
    test_intermediate_collision()
    test_two_revolutions()
    test_synchronized_siblings()
    test_close_hinge_and_uncertified_interval()
    test_clipped_gap_is_not_a_measurement()
    test_common_ancestor_and_fixed_contact()
    test_reject_invalid_path()
    print("PASS mechanism motion")
