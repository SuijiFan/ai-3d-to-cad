"""Seven petal observer. Each fork spreads two pads across the adjacent unsupported arc."""

import math

import manifold3d as m3d
import numpy as np

from .bloom_robot import _ANGLE, _core, _shaft
from .mechanism_suite import _extract, _feature, _preserve


_AZIMUTH = {name: -90+i*(360/7) for i, name in enumerate(
    ("front", "front_right", "right", "back_right", "back_left", "left", "front_left"))}
_EARS = [(-8.3, -4.4), (4.4, 8.3)]


def _fork():
    def pod(center, size):
        return m3d.Manifold.sphere(1, 20).scale(size).translate(center)

    hull = m3d.Manifold.batch_hull
    root = _shaft(41, -45, 6.5, -3.5, 3.5)
    stem = _shaft(45, -34, 3.7, -3.5, 3.5)
    fork = hull([root, stem])
    throat = pod([54, 0, -16], [4, 10, 9])
    fork += hull([stem, throat])
    for d in (-1, 1):
        cheek = pod([60, 11*d, 9], [5, 8, 16])
        toe = pod([52.8, 17.5*d, 53.7], [5, 5.3, 5])
        fork += hull([throat, cheek]) + hull([cheek, toe])
    # The two end faces share one horizontal plane when unfolded.
    a = math.radians(_ANGLE)
    fork = fork.trim_by_plane([-math.sin(a), 0, math.cos(a)], -74)
    return fork.trim_by_plane([0, 0, -1], -56).trim_by_plane([-1, 0, 0], -62)


def source():
    body = _core()
    side = _fork() + _shaft(41, -45, 6.5, -8.3, 8.3)
    for lo, hi in _EARS:
        side += m3d.Manifold.batch_hull([_shaft(x, -45, 6.5, lo, hi) for x in (15, 41)])
    for angle in _AZIMUTH.values():
        body += side.rotate([0, 0, angle])
    # Parallel flats keep the optical axis centred on an odd-sided blank.
    return body.trim_by_plane([0, 1, 0], -61.5).trim_by_plane([0, -1, 0], -61.5)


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

        ops.append(dict(_extract(part, [36, -23, -54], [66, 23, 60]), rotate_z_deg=angle))
        ops.append(cut("body", [33, -4, -53], [37, 4, -37]))
        for lo, hi in _EARS:
            ops.append(cut(part, [35, lo-0.9, -52], [49, hi+0.9, -37]))
            ops.append(_feature("body", "add", point(41, lo, -45), point(41, hi, -45), 6.5))
        pins.append(dict(op="pivot", name=pin, base="body", mate=part,
                         start_mm=point(41, -9, -45), end_mm=point(41, 9, -45),
                         radius_mm=1.95, clearance_mm=0.4, head_radius_mm=3.7, head_height_mm=2,
                         min_wall_mm=1.6, min_bearing_mm=3.2))
        joints += [dict(name=name, kind="revolute", parent="body", child=part,
                        origin_mm=point(41, 0, -45), axis=[-dy, dx, 0], limits=[0, _ANGLE]),
                   dict(name="carry_"+pin, kind="fixed", parent="body", child=pin)]
        for suffix, y in (("_a", 17.5), ("_b", -17.5)):
            pad = np.array(point(52.8, y, 53.7))
            protected.append(_preserve("pad_"+name+suffix, part, (pad-3).tolist(), (pad+3).tolist()))
        pull.append(dict(part=pin, direction=[dy, -dx, 0], distance_mm=105, step_mm=1))
        lift.append(dict(part=part, direction=[dx, dy, 0], distance_mm=95, step_mm=1))
    sight = dict(name="sight", kind="cylinder", parent="body", start_mm=[0, -27, 16],
                 end_mm=[0, -145, 16], radius_mm=11, active="target")
    support = dict(density_g_cm3=1.2, min_margin_mm=40,
                   masses=[dict(part="body", point_mm=[0, -14, 16], mass_g=35)])
    return dict(mesh_sha256=sha, title="Iris   /   seven shields and fourteen pads", process="fdm",
                printer="bambu_x1c", material="PLA", use_case="Support a desk observer with two adjacent feet short.",
                assumptions=["Open off the desk. Fixed angles, solid model, assumed 35 g sensor load.",
                             "No drives, detents, pin clips or optics."],
                operations=ops+pins, removals=pull+lift, keepouts=[], protected=protected,
                mechanism=dict(joints=joints, waypoints=[dict.fromkeys(_AZIMUTH, _ANGLE)],
                               clearance_mm=0.15, envelopes=[sight], support=support))
