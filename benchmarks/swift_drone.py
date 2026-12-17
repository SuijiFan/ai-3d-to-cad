"""Swift: tandem rotor cages on a folding open frame, millimetres, +Z up."""

import manifold3d as m3d

from .mechanism_suite import _box, _disc, _extract, _feature, _preserve


def _beam(a, b, radius, lo, hi):
    return m3d.Manifold.batch_hull([_disc(*p, radius, lo, hi, 24) for p in (a, b)])


def _wing():
    # Two straight-through guards. Their crossed rails are below the disc keep-outs.
    rim = m3d.CrossSection([[(30.2, -5), (33.3, -5), (33.3, 4.2), (32.5, 5),
                             (31, 5), (30.2, 4.2)]]).revolve(64)
    pad = _disc(0, 0, 8.5, -5, -1) - _disc(0, 0, 2.5, -6, 0)
    for s in (-1, 1):
        pad += _beam((s*5, 0), (s*31, 0), 1.8, -5, -2)
        pad += _beam((0, s*5), (0, s*31), 1.8, -5, -2)
    cell = rim + pad.rotate([0, 0, 45])
    # Hinge rail splits into diagonal stays. The outboard beam ties the guards together.
    wing = _box([7, -22, -2.75], [33, 22, 2.75])
    wing += _beam((98, -20.5), (98, 20.5), 2.1, -3, 3)
    wing += _beam((55, -5.5), (55, 5.5), 2.2, -3, 3)
    for s in (-1, 1):
        wing += cell.translate([69, s*35, 0])
        wing += _beam((30, s*16), (37, s*24), 3.1, -2.75, 2.75)
        wing += _beam((30, s*16), (55, s*5.5), 2.5, -2.75, 2.75)
    return wing


def source():
    """A single fused scan target. Recessed tray between two lower runners."""
    spine = _beam((0, -38), (0, 38), 11.5, -6, 10)
    for x in (-9, 9):
        spine += _beam((x, -66), (x, 66), 2.5, -10, -4)
    for s in (-1, 1):
        hoop = _disc(0, s*69.5, 11.5, -8, -3) - _disc(0, s*69.5, 7, -10, 0)
        spine += hoop
    wing = _wing()
    body = spine + wing + wing.mirror([1, 0, 0])
    return body - _beam((0, -37), (0, 37), 8.5, -3, 11)


def plan(sha):
    ops, joints, envelopes, protected = [], [], [], []
    locks, pins, wings, pivots = [], [], [], []
    for side, sign in (("left", -1), ("right", 1)):
        wing, pin, lock = "wing_"+side, "pin_"+side, "lock_"+side
        x = sign * 22

        def strip(a, b, lo, hi):
            first, last = sorted((sign*a, sign*b))
            return [first, lo, -11], [last, hi, 11]

        # The frame carries the centre tongue; the wing straddles it with two ears.
        ops += [_extract(wing, *strip(22, 104, -82, 82)),
                _feature("body", "cut", *strip(12.5, 23, -23, -11)),
                _feature("body", "cut", *strip(12.5, 23, 11, 23)),
                _feature("body", "add", [x, -11, 0], [x, 11, 0], 8.5),
                _feature(wing, "cut", *strip(21, 34, -11.75, 11.75))]
        for a, b in [(-22, -11.75), (11.75, 22)]:
            ops.append(_feature(wing, "add", [x, a, 0], [x, b, 0], 8.5))

        def shaft(name, at, radius, head):
            return dict(op="pivot", base="body", mate=wing, name=name,
                        start_mm=[at, -22.6, 0], end_mm=[at, 22.6, 0],
                        radius_mm=radius, clearance_mm=.35, head_radius_mm=head,
                        head_height_mm=2, min_wall_mm=1.25, min_bearing_mm=7)

        pivots.extend([shaft(pin, x, 2, 3.25),
                       dict(shaft(lock, x+sign*5.55, 1.05, 1.9), lock_test_deg=10)])
        joints.extend([dict(kind="revolute", name="fold_"+side, parent="body", child=wing,
                            origin_mm=[x, 0, 0], axis=[0, -sign, 0], limits=[0, 90]),
                       dict(kind="fixed", name="retain_"+side, parent="body", child=pin)])
        for pos, cy in (("fore", -35), ("aft", 35)):
            envelopes.append(dict(kind="cylinder", name="disc_"+side+"_"+pos, parent=wing,
                                  start_mm=[sign*69, cy, .4], end_mm=[sign*69, cy, 4.6],
                                  radius_mm=28.5, active="path"))
            protected.append(_preserve("hub_"+side+"_"+pos, wing, *strip(60, 78, cy-9, cy+9)))
        for moves, name in ((locks, lock), (pins, pin)):
            moves.append(dict(part=name, direction=[0, -1, 0], distance_mm=110, step_mm=1))
        wings.append(dict(part=wing, direction=[sign, 0, 0], distance_mm=40, step_mm=1))

    return dict(mesh_sha256=sha, title="Swift   /   tandem folding cage", process="fdm",
                printer="bambu_x1c", material="PLA",
                use_case="Fold both tandem cages upward into a shallow travel case after unlocking.",
                assumptions=["Both lock pins removed for folding. Four reserved discs remain on the wings.",
                             "Empty tray and hub pads. No drive, retention, strength or flight verification."],
                protected=protected, operations=ops+pivots, keepouts=[], removals=locks+pins+wings,
                mechanism=dict(joints=joints, envelopes=envelopes, clearance_mm=.15,
                               target_box_mm=[72, 178, 118], waypoints=[dict(fold_left=90, fold_right=90)],
                               gauges=[dict(name="stowed_spacing", first="wing_left", second="wing_right",
                                            point_a_mm=[-69, -67, 0], point_b_mm=[69, -67, 0],
                                            target_mm=44, tolerance_mm=.01)]))
