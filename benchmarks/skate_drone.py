"""Skate: two open bow frames closing across the short dimension of a case."""

import manifold3d as m3d

from .manta_drone import _curve
from .mechanism_suite import _box, _extract, _feature, _preserve


_X, _Y = 49, 68
_HINGE = 19
_AXLE_Z = 3.45  # Set both the sleeve and the guard bases on the same print plane.


def _bow():
    # A vaulted bridge leaves a through-opening between the two nacelles.
    half = _curve([(0, 26), (15, 28), (39, 29), (53, 37),
                   (35, 42), (28, 54), (23, 68),
                   (18, 82), (22, 99), (0, 106),
                   (0, 88), (0, 56), (0, 26)])
    half -= _curve([(10, 32), (15, 32), (23, 33), (34, 36),
                    (26, 40), (23, 45), (18, 48),
                    (15, 43), (13, 38), (10, 32)])
    bow = half + half.mirror([1, 0])
    bow -= _curve([(0, 35), (9, 36), (28, 87), (0, 102),
                   (-28, 87), (-9, 36), (0, 35)])
    frame = bow.extrude(3.4).translate([0, 0, -5])
    frame += _box([-7.4, 16, -5], [7.4, 32, .6])
    # Rolled guard rims and three swept webs below each reserved rotor disc.
    lip = m3d.CrossSection([[(0, -5), (31.8, -5), (32.5, -4.1),
                             (32.5, 4.1), (31.8, 5), (0, 5)]]).revolve(72)
    bore = m3d.Manifold.cylinder(12, 30.2, circular_segments=72, center=True)
    arm = _curve([(3, -1), (12, -2), (21, -1), (32, 8),
                  (33, 10), (32, 12), (30, 11),
                  (20, 4), (13, 2), (3, 2),
                  (1, 1), (1, 0), (3, -1)])
    hub = m3d.Manifold.cylinder(3.6, 6.8, circular_segments=36).translate([0, 0, -5])
    for angle in (0, 120, 240):
        hub += arm.rotate(angle).extrude(2.7).translate([0, 0, -5])
    hub ^= m3d.Manifold.cylinder(12, 31.4, circular_segments=72, center=True)
    hub -= m3d.Manifold.cylinder(8, 2.4, circular_segments=28).translate([0, 0, -6])
    for x in (-_X, _X):
        frame += lip.translate([x, _Y, 0])
        frame -= bore.translate([x, _Y, 0])
        frame += hub.translate([x, _Y, 0])
    return frame


def source():
    """Return the unsegmented single-piece blank, centred at the inspection origin."""
    bridge = _box([-15.6, -_HINGE, -5], [15.6, _HINGE, .6])
    opening = m3d.CrossSection.square([14, 7], center=True).offset(2.5, circular_segments=24)
    bridge -= opening.extrude(12).translate([0, 0, -6])
    bow = _bow()
    return bridge + bow + bow.mirror([0, 1, 0])


def plan(sha):
    ops, pivots, joints, discs, protected = [], [], [], [], []
    locks, pins, bows = [], [], []
    for side, sign in (("fore", -1), ("aft", 1)):
        y = sign * _HINGE
        bow, pin, lock = "bow_"+side, "pin_"+side, "lock_"+side

        def band(x0, x1, a, b):
            low, high = sorted([sign*a, sign*b])
            return [x0, low, -12], [x1, high, 12]

        ops.extend([_extract(bow, *band(-90, 90, _HINGE, 110)),
                    _feature("body", "cut", *band(-8.1, 8.1, 9.5, 21)),
                    _feature(bow, "cut", *band(-16, -7.4, 18, 28)),
                    _feature(bow, "cut", *band(7.4, 16, 18, 28)),
                    _feature(bow, "add", [-7.4, y, _AXLE_Z], [7.4, y, _AXLE_Z], 8.45)])
        for a, b in [(-15.6, -8.1), (8.1, 15.6)]:
            ops.append(_feature("body", "add", [a, y, _AXLE_Z], [b, y, _AXLE_Z], 8.45))

        def shaft(name, at, radius, head):
            return dict(op="pivot", base="body", mate=bow, name=name,
                        start_mm=[-16.25, at, _AXLE_Z], end_mm=[16.25, at, _AXLE_Z],
                        radius_mm=radius, clearance_mm=.35, head_radius_mm=head,
                        head_height_mm=2, min_wall_mm=1.25, min_bearing_mm=7)

        pivots.extend([shaft(pin, y, 1.95, 3.2),
                       dict(shaft(lock, y + sign*5.6, 1.1, 2), lock_test_deg=10)])
        joints.extend([dict(kind="revolute", name="fold_"+side, parent="body", child=bow,
                            origin_mm=[0, y, _AXLE_Z], axis=[sign, 0, 0], limits=[0, 90]),
                       dict(kind="fixed", name="carry_"+side, parent="body", child=pin)])
        for pos, x in (("left", -_X), ("right", _X)):
            discs.append(dict(kind="cylinder", name="disc_"+side+"_"+pos, parent=bow,
                              start_mm=[x, sign*_Y, .4], end_mm=[x, sign*_Y, 4.6],
                              radius_mm=28.5, active="path"))
            protected.append(_preserve("hub_"+side+"_"+pos, bow, *band(x-7, x+7, _Y-7, _Y+7)))
        for moves, name in ((locks, lock), (pins, pin)):
            moves.append(dict(part=name, direction=[-1, 0, 0], distance_mm=110, step_mm=1))
        bows.append(dict(part=bow, direction=[0, sign, 0], distance_mm=40, step_mm=1))
    return dict(mesh_sha256=sha, title="Skate   /   twin vaulted bows", process="fdm",
                printer="bambu_x1c", material="PLA",
                use_case="Fold the front and rear rotor pairs upright into a short, wide storage case.",
                assumptions=["Remove both lock pins before folding. All four rotor envelopes travel with their guards.",
                             "Bored pads only. Motor fit, shaft retention, wiring, strength and flight are unverified."],
                protected=protected, operations=ops+pivots, keepouts=[], removals=locks+pins+bows,
                mechanism=dict(joints=joints, envelopes=discs, clearance_mm=.15,
                               target_box_mm=[205, 78, 135], waypoints=[dict(fold_fore=90, fold_aft=90)],
                               gauges=[dict(name="bow_spacing", first="bow_fore", second="bow_aft",
                                            point_a_mm=[49, -99, 0], point_b_mm=[49, 99, 0],
                                            target_mm=2*(_HINGE + _AXLE_Z), tolerance_mm=.01)]))
