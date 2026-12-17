"""Bloom. Four curved shields unfold into the stance of a desk observer."""

import manifold3d as m3d
import numpy as np
from scipy.interpolate import CubicSpline

from .mechanism_suite import _extract, _feature, _preserve


_ANGLE = 128
_SIDES = {"front": (0, -1), "right": (1, 0), "back": (0, 1), "left": (-1, 0)}


def _shield():
    # Sections along the organic shield. Convex spine and curled edges.
    stations = np.array([[-36, 36, 4, 4.1], [-23, 44, 15, 4.2], [-5, 51, 23, 4.2],
                         [15, 52, 26, 4], [34, 47, 23, 3.8], [47, 40, 17, 3.4],
                         [56, 32, 4, 2.4]])
    z = np.linspace(-36, 56, 33)
    r, width, thick = CubicSpline(stations[:, 0], stations[:, 1:])(z).T
    n = 32
    t = np.arange(n) * (2*np.pi/n)
    y = width[:, None] * np.sin(t)
    x = r[:, None] - 0.014*y*y + thick[:, None] * np.cos(t)
    # Circularly indexed strips, flat end caps.
    v = np.stack([x, y, np.broadcast_to(z[:, None], x.shape)], axis=-1).reshape(-1, 3)
    i = np.arange(len(v)-n)
    j = i + 1 - n*(i % n == n-1)
    k = np.arange(1, n-1)
    cap = np.column_stack([0*k, k+1, k])
    faces = np.vstack([np.column_stack([i, j, j+n]), np.column_stack([i, j+n, i+n]),
                       cap, cap[:, ::-1]+len(v)-n])
    shell = m3d.Manifold(m3d.Mesh(v.astype('f4'), faces.astype('u4')))
    # First plane gives a bed datum. Second becomes a horizontal foot at deployment.
    a = np.radians(_ANGLE)
    shell = shell.trim_by_plane([-1, 0, 0], -54).trim_by_plane([-np.sin(a), 0, np.cos(a)], -63)
    for side in (-1, 1):
        vent = m3d.Manifold.sphere(1, 32).scale([20, 2.5, 13]).translate([46, 9*side, -9])
        shell -= vent
    return shell


def _shaft(x, z, radius, y0, y1):
    return m3d.Manifold.cylinder(y1-y0, radius, circular_segments=40).rotate([-90, 0, 0]).translate([x, y0, z])


def _core():
    core = [(0, -56), (16, -56), (19, -54), (20, -51), (20, -39), (19, -37), (15, -35),
            (13, -29), (12, -19), (12, -8), (15, -6), (15, -3), (11, -3), (11, 0),
            (16, 0), (19, 3), (21, 8), (21, 24), (20, 28), (17, 32), (12, 35),
            (7, 36), (0, 36)]
    optic = [(0, 14), (13.5, 14), (13.5, 22), (12.5, 23), (10.5, 23), (10.5, 21),
             (9, 21), (9, 23.5), (8, 24.5), (6, 25), (0, 25.5)]
    body = m3d.CrossSection([core]).revolve(64)
    body += m3d.CrossSection([optic]).revolve(64).rotate([90, 0, 0]).translate([0, 0, 16])
    return body


def source():
    """One seamless casting, including the central sensor and all four shields."""
    body = _core()
    shield = _shield() + m3d.Manifold.batch_hull([_shaft(33, -45, 6.5, -5, 5),
                                                  _shaft(37, -35, 3.5, -5, 5)])
    root = _shaft(33, -45, 6.5, -12, 12)
    for y in (-12, 6):
        root += m3d.Manifold.batch_hull([_shaft(x, -45, 6.5, y, y+6) for x in (13, 33)])
    side = shield + root
    for angle in range(0, 360, 90):
        body += side.rotate([0, 0, angle])
    return body


def plan(sha):
    ops, pins, joints, pull, lift, goal = [], [], [], [], [], {}
    protected = [_preserve("lens", "body", [-12, -26, 4], [12, -16, 28])]
    for name, (dx, dy) in _SIDES.items():
        part, pin = "petal_"+name, "pin_"+name

        def point(r, y, z):
            return [r*dx-y*dy, y*dx+r*dy, z]

        def bounds(lo, hi):
            a, b = point(*lo), point(*hi)
            return np.minimum(a, b).tolist(), np.maximum(a, b).tolist()

        ops.append(_extract(part, *bounds([28, -27, -54], [60, 27, 60])))
        # Replace the fused side cheeks with separated bearing ears.
        ops.append(_feature("body", "cut", *bounds([25, -5.7, -53], [29, 5.7, -37])))
        for lo, hi in ((-12, -6), (6, 12)):
            ops.append(_feature(part, "cut", *bounds([27, lo-1, -52], [41, hi+1, -37])))
            ops.append(_feature("body", "add", point(33, lo, -45), point(33, hi, -45), 6.5))
        pins.append(dict(op="pivot", name=pin, base="body", mate=part,
                         start_mm=point(33, -13, -45), end_mm=point(33, 13, -45),
                         radius_mm=2.2, clearance_mm=0.4, head_radius_mm=4.4, head_height_mm=2,
                         min_wall_mm=1.6, min_bearing_mm=4))
        joints += [dict(name=name, kind="revolute", parent="body", child=part,
                        origin_mm=point(33, 0, -45), axis=[-dy, dx, 0], limits=[0, _ANGLE]),
                   dict(name="carry_"+pin, kind="fixed", parent="body", child=pin)]
        protected.append(_preserve("pad_"+name, part, *bounds([39, -10, 29], [53, 10, 48])))
        pull.append(dict(part=pin, direction=[dy, -dx, 0], distance_mm=75, step_mm=1))
        lift.append(dict(part=part, direction=[dx, dy, 0], distance_mm=50, step_mm=1))
        goal[name] = _ANGLE
    sight = dict(name="sight", kind="cylinder", parent="body", start_mm=[0, -27, 16],
                 end_mm=[0, -145, 16], radius_mm=11, active="target")
    return dict(mesh_sha256=sha, title="Bloom   /   four shields become feet", process="fdm",
                printer="bambu_x1c", material="PLA", use_case="Deploy a desk observer and clear its viewing port.",
                assumptions=["Passive mockup, opened off the desk. Lens is solid geometry.",
                             "Hold the angles externally. No drives, detents, pin clips or optics."],
                operations=ops+pins, removals=pull+lift, keepouts=[], protected=protected,
                mechanism=dict(joints=joints, waypoints=[goal], clearance_mm=0.15, envelopes=[sight]))
