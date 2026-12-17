"""Manta: vertical book-fold of two staggered twin ducts, dimensions in mm."""

import manifold3d as m3d
import numpy as np

from .mechanism_suite import _box, _extract, _feature, _preserve


_PORTS = (("fore", 92, -36), ("aft", 73, 38))


def _curve(points):
    """Closed chain of cubic Bezier segments with shared endpoints."""
    t = np.linspace(0, 1, 12, endpoint=False)[:, None]
    weights = np.hstack(((1-t)**3, 3*t*(1-t)**2, 3*t**2*(1-t), t**3))
    verts = np.vstack([weights @ points[i:i+4] for i in range(0, len(points)-1, 3)])
    return m3d.CrossSection([verts], m3d.FillRule.EvenOdd)


def _wing():
    # Long swept tip, cutback trailing edge and a load path around both ports.
    foil = _curve([(35, -27), (36, -40), (66, -81), (103, -71),
                   (125, -65), (151, -36), (153, -6),
                   (154, 5), (150, 5), (145, 2),
                   (119, -13), (114, 22), (108, 41),
                   (102, 60), (77, 84), (57, 83),
                   (46, 82), (35, 49), (35, 28),
                   (35, 10), (35, -6), (35, -27)])
    foil -= _curve([(41, -32), (48, -47), (66, -62), (56, -44),
                    (49, -31), (38, -25), (41, -32)])
    foil -= _curve([(131, -44), (137, -40), (151, -11), (142, -13),
                    (133, -15), (127, -47), (131, -44)])
    wing = foil.extrude(6).translate([0, 0, -3])
    wing += _box([10, -28, -3.8], [39, 28, 3.8])
    # Chamfered lips and three swept spokes support a bored pad below each disc.
    lip = m3d.CrossSection([[(0, -7), (34, -7), (35.8, -5.2), (35.8, 5.2),
                             (34, 7), (0, 7)]]).revolve(64)
    bore = m3d.CrossSection([[(0, -8), (33, -8), (30.8, -5), (30.8, 5),
                              (33, 8), (0, 8)]]).revolve(64)
    blade = _curve([(3, -3), (16, -3), (26, 3), (33, 9),
                    (36, 12), (33, 14), (30, 12),
                    (21, 6), (14, 2), (3, 3),
                    (0, 3), (0, -3), (3, -3)])
    pad = m3d.Manifold.cylinder(5.5, 8, circular_segments=36).translate([0, 0, -7])
    for a in (0, 120, 240):
        pad += blade.rotate(a).extrude(3.5).translate([0, 0, -6])
    pad -= m3d.Manifold.cylinder(9, 2.8, circular_segments=28).translate([0, 0, -9])
    for _, x, y in _PORTS:
        wing += lip.translate([x, y, 0])
        wing -= bore.translate([x, y, 0])
        wing += pad.translate([x, y, 0])
    return wing


def source():
    """Single unlabeled solid centered on its inspection box. Nose along -Y."""
    bulb = m3d.Manifold.sphere(1, 32)
    spine = m3d.Manifold.batch_hull([
        bulb.scale([11, 18, 9]).translate([0, -72, 0]),
        bulb.scale([14, 46, 13]).translate([0, -10, 0]),
        bulb.scale([5, 16, 5]).translate([0, 74, 0])])
    spine += bulb.scale([9, 24, 7]).translate([0, -55, 6])
    for y in (15, 22, 29, 36):
        spine -= _box([-6, y, 6], [6, y+3, 14])
    wing = _wing()
    return spine + wing + wing.mirror([1, 0, 0])


def plan(sha):
    ops, joints, envelopes, protected = [], [], [], []
    locks, pins, wings, pivots = [], [], [], []

    for side, sign in (("left", -1), ("right", 1)):
        wing, pin, lock = "wing_"+side, "pin_"+side, "lock_"+side
        x = sign * 24

        def strip(a, b, lo, hi):
            first, last = sorted((sign*a, sign*b))
            return [first, lo, -15], [last, hi, 15]

        ops += [_extract(wing, *strip(24, 160, -95, 95)),
                _feature("body", "cut", *strip(14.15, 25, -17, 17)),
                _feature(wing, "cut", *strip(23, 34.5, -29, -16.25)),
                _feature(wing, "cut", *strip(23, 34.5, 16.25, 29)),
                _feature(wing, "add", [x, -16.25, 0], [x, 16.25, 0], 8.9)]
        for a, b in [(-28, -17), (17, 28)]:
            ops.append(_feature("body", "add", [x, a, 0], [x, b, 0], 8.9))

        def shaft(name, at, radius, head):
            return dict(op="pivot", base="body", mate=wing, name=name,
                        start_mm=[at, -28.65, 0], end_mm=[at, 28.65, 0],
                        radius_mm=radius, clearance_mm=0.35, head_radius_mm=head,
                        head_height_mm=2, min_wall_mm=1.25, min_bearing_mm=7)

        pivots.extend([shaft(pin, x, 2.2, 3.4),
                       dict(shaft(lock, x + sign*5.8, 1.15, 2), lock_test_deg=10)])
        joints.extend([dict(kind="revolute", name="fold_"+side, parent="body", child=wing,
                            origin_mm=[x, 0, 0], axis=[0, -sign, 0], limits=[0, 90]),
                       dict(kind="fixed", name="retain_"+side, parent="body", child=pin)])
        for pos, cx, cy in _PORTS:
            envelopes.append(dict(kind="cylinder", name="disc_"+side+"_"+pos, parent=wing,
                                  start_mm=[sign*cx, cy, .4], end_mm=[sign*cx, cy, 4.6],
                                  radius_mm=28.5, active="path"))
            protected.append(_preserve("rim_"+side+"_"+pos, wing,
                                       *strip(cx-3, cx+3, cy-36, cy-31)))
        for moves, name in ((locks, lock), (pins, pin)):
            moves.append(dict(part=name, direction=[0, -1, 0], distance_mm=130, step_mm=1))
        wings.append(dict(part=wing, direction=[sign, 0, 0], distance_mm=40, step_mm=1))

    return dict(mesh_sha256=sha, title="Manta   /   twin folding ducts", process="fdm",
                printer="bambu_x1c", material="PLA",
                use_case="Bench check for compact storage with all four rotor envelopes retained.",
                assumptions=["Remove both lock pins, fold upward, unfold before re-locking.",
                             "Disc keep-outs only. No hardware retention, motor fits, wiring, loads or flight validation."],
                protected=protected, operations=ops+pivots, keepouts=[], removals=locks+pins+wings,
                mechanism=dict(joints=joints, envelopes=envelopes, clearance_mm=.15,
                               waypoints=[dict(fold_left=90, fold_right=90)],
                               gauges=[dict(name="stowed_spacing", first="wing_left", second="wing_right",
                                            point_a_mm=[-92, -69, 0], point_b_mm=[92, -69, 0],
                                            target_mm=48, tolerance_mm=.01)]))
