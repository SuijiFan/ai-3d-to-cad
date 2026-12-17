"""Visualize the same link geometry and joint-space path that passed readback."""

import numpy as np
from matplotlib.figure import Figure

from .mechanism_motion import transforms
from .model_views import _surface, PART_COLORS, _INK, _MUTED, _save


def _pose(meshes, frames, camera):
    vertices, faces, normals, colors = [], [], [], []
    start = 0
    for i, (name, mesh) in enumerate(meshes.items()):
        matrix = frames[name]
        vertices.append((mesh.vertices @ matrix[:3, :3].T + matrix[:3, 3]) @ camera)
        normals.append(mesh.vertex_normals @ matrix[:3, :3].T @ camera)
        faces.append(mesh.faces + start)
        colors.append(np.full(len(mesh.faces), i % len(PART_COLORS)))
        start += len(mesh.vertices)
    return tuple(np.concatenate(a) for a in (vertices, faces, normals, colors))


def render_path(meshes, mech, output):
    joints = [j.model_dump() for j in mech.joints]
    route = [dict.fromkeys(mech.waypoints[0], 0.), *mech.waypoints]
    if len(route) == 2:
        route.insert(1, {k: v/2 for k, v in route[1].items()})
    indices = np.unique(np.linspace(0, len(route)-1, min(4, len(route))).round().astype(int))
    eye = np.array([.21, -.46, 1.])
    eye /= np.linalg.norm(eye)
    right = np.cross([0, 1, 0], eye)
    right /= np.linalg.norm(right)
    camera = np.column_stack((right, np.cross(eye, right), eye))
    images = [_pose(meshes, transforms(joints, route[i]), camera) for i in indices]
    width, height = 1040, 960
    spans = np.array([np.ptp(x[0], axis=0) for x in images])
    scale = .95 / np.max(spans[:, :2] / [width, height])
    fig = Figure(figsize=(5*len(images), 6.4), dpi=126)
    fig.text(.025, .927, "Motion review", color=_INK, weight="bold", fontsize=18)
    fig.text(.975, .927, f"{len(meshes)} links    /    {len(mech.waypoints[0])} moving axes    /    "
             f"clearance target {mech.clearance_mm:g} mm", ha="right", color=_MUTED, fontsize=11)
    for col, (i, (v, f, n, c)) in enumerate(zip(indices, images)):
        ax = fig.add_axes([(col+.03)/len(images), .16, .94/len(images), .69])
        ax.axis("off")
        v = (v - (v.max(axis=0)+v.min(axis=0))/2) * scale + [width/2, height/2, 0]
        ax.imshow(_surface(v, f, n, c, width, height), interpolation="hanning", origin="lower")
        caption = ("Home" if i == 0 else "Target" if i == len(route)-1 else
                   "Midpoint" if len(mech.waypoints) == 1 else f"Pose {i}")
        x = (col+.5)/len(images)
        fig.text(x, .124, caption, color=_INK, fontsize=13, weight="bold", ha="center")
        fig.text(x, .078, "  /  ".join(f"{v:g}" for v in route[i].values()), color=_MUTED,
                 fontsize=9, ha="center")
    units = {j.name: "deg" if j.kind == "revolute" else "mm" for j in mech.joints}
    labels = [f"{key} ({units[key]})" for key in route[0]]
    fig.text(.5, .021, "    /    ".join(labels), color=_MUTED, fontsize=9, ha="center")
    _save(fig, output)


def export_motion(meshes, mech, folder):
    from .motion_glb import export_motion_glb
    export_motion_glb(meshes, mech, folder / "motion.glb")
    render_path(meshes, mech, folder / "motion.png")
