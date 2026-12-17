"""Six shields, with one-foot-out support as the design requirement."""

import math

import manifold3d as m3d
import numpy as np

from .bloom_robot import _ANGLE, _core, _shaft, _shield
from .mechanism_suite import _extract, _feature, _preserve


_AZIMUTH = dict(front=-90, front_right=-30, back_right=30, back=90, back_left=150, front_left=-150)
_EARS = [(-8.8, -4.6), (4.6, 8.8)]


def source():
    """Fuse a six-lobed blank around the same sensor silhouette as Bloom."""
    body = _core()
    shield = _shield().scale([1, 0.72, 1])
    side = shield + m3d.Manifold.batch_hull([_shaft(34, -45, 6.5, -3.6, 3.6),
                                            _shaft(37, -35, 3.5, -3.6, 3.6)])
    side += _shaft(34, -45, 6.5, -8.8, 8.8)
    for lo, hi in _EARS:
        side += m3d.Manifold.batch_hull([_shaft(x, -45, 6.5, lo, hi) for x in (15, 34)])
    for angle in _AZIMUTH.values():
        body += side.rotate([0, 0, angle])
    return body


def plan(sha):
    ops, pins, joints, pull, lift = [], [], [], [], []
    protected = [_preserve("lens", "body", [-12, -26, 4], [12, -16, 28])]
    for name, angle in _AZIMUTH.items():
        part, pin = "petal_"+name, "pin_"+name
        dx, dy = math.cos(math.radians(angle)), math.sin(math.radians(angle))

        def point(r, y, z):
            return [r*dx-y*dy, y*dx+r*dy, z]

        def cut(target, lo, hi):
            op = _feature(target, "cut", lo, hi)
            op["geometry"]["rotate_z_deg"] = angle
            return op

        ops.append(dict(_extract(part, [29, -19, -54], [60, 19, 60]), rotate_z_deg=angle))
        ops.append(cut("body", [26, -4.2, -53], [30, 4.2, -37]))
        for lo, hi in _EARS:
            ops.append(cut(part, [28, lo-1, -52], [41, hi+1, -37]))
            ops.append(_feature("body", "add", point(34, lo, -45), point(34, hi, -45), 6.5))
        pins.append(dict(op="pivot", name=pin, base="body", mate=part,
                         start_mm=point(34, -9.5, -45), end_mm=point(34, 9.5, -45),
                         radius_mm=2, clearance_mm=0.4, head_radius_mm=3.8, head_height_mm=2,
                         min_wall_mm=1.6, min_bearing_mm=3.5))
        joints += [dict(name=name, kind="revolute", parent="body", child=part,
                        origin_mm=point(34, 0, -45), axis=[-dy, dx, 0], limits=[0, _ANGLE]),
                   dict(name="carry_"+pin, kind="fixed", parent="body", child=pin)]
        pad = np.array(point(44, 0, 40))
        protected.append(_preserve("pad_"+name, part, (pad-4).tolist(), (pad+4).tolist()))
        pull.append(dict(part=pin, direction=[dy, -dx, 0], distance_mm=85, step_mm=1))
        lift.append(dict(part=part, direction=[dx, dy, 0], distance_mm=75, step_mm=1))
    sight = dict(name="sight", kind="cylinder", parent="body", start_mm=[0, -27, 16],
                 end_mm=[0, -145, 16], radius_mm=11, active="target")
    support = dict(density_g_cm3=1.2, min_margin_mm=40,
                   masses=[dict(part="body", point_mm=[0, -14, 16], mass_g=35)])
    return dict(mesh_sha256=sha, title="Lotus   /   six shields become feet", process="fdm",
                printer="bambu_x1c", material="PLA", use_case="Support a desk observer if one foot stops short.",
                assumptions=["Open off the desk. Fixed angles, solid model, assumed 35 g sensor load.",
                             "No drives, detents, pin clips or optics."],
                operations=ops+pins, removals=pull+lift, keepouts=[], protected=protected,
                mechanism=dict(joints=joints, waypoints=[dict.fromkeys(_AZIMUTH, _ANGLE)],
                               clearance_mm=0.15, envelopes=[sight], support=support))
