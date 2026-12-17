"""Orthographic mesh inspection in millimetres. Front is +Z, right is +X, up is +Y."""

from pathlib import Path

import numpy as np
import trimesh
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.patches import PathPatch, Rectangle
from matplotlib.path import Path as PlotPath
from matplotlib.ticker import MaxNLocator
from PIL import Image
from scipy.ndimage import uniform_filter


PART_COLORS = (
    (63, 135, 205), (249, 142, 64), (43, 174, 149), (151, 118, 212),
    (237, 194, 63), (215, 91, 116), (58, 90, 128), (121, 193, 219),
    (170, 177, 70), (191, 115, 80), (102, 95, 176), (29, 125, 132),
)
_INK, _MUTED, _LINE = "#192F41", "#52697D", "#D6E0E7"


def _sheet(parts, title, sub, rows, cols):
    if not parts:
        raise ValueError("At least one mesh is required")
    footer = .35 + .33 * ((len(parts) + 2) // 3)
    height = (8.8 if rows > 1 else 6.0) + footer
    fig = Figure(figsize=(14, height), dpi=150, facecolor="white")
    fig.text(.047, 1-.40/height, title, va="center", fontsize=19, weight="bold", color=_INK)
    fig.text(.965, 1-.40/height, sub, ha="right", va="center", fontsize=11, color=_MUTED)
    fig.subplots_adjust(left=.065, right=.965, top=1-1.11/height, bottom=(footer+.46)/height,
                        wspace=.15, hspace=.32)
    fig.add_artist(Rectangle((.047, footer/height), .918, .0015, color=_LINE))
    for i, name in enumerate(parts):
        x, y = .048 + (i % 3)*.312, (footer-.31-(i//3)*.33)/height
        color = np.array(PART_COLORS[i % len(PART_COLORS)]) / 255
        fig.add_artist(Rectangle((x, y-.073/height), .011, .146/height, color=color))
        label = f"{i+1:02}   {name}"
        fig.text(x+.018, y, label, va="center", fontsize=min(10, 460/len(label)), color=_INK)
    return fig, fig.subplots(rows, cols, squeeze=False).ravel()


def _axes(ax, title, direction, labels):
    ax.set_title(title, loc="left", fontsize=12, weight="bold", color=_INK, pad=11)
    ax.set_title(direction, loc="right", fontsize=10, color=_MUTED, pad=11)
    if not labels:
        ax.set_axis_off()
        return
    for spine in ax.spines.values():
        spine.set_color(_LINE)
    ax.tick_params(colors=_MUTED, labelsize=8, length=3, width=.6)
    ax.set_xlabel(labels[0]+"  (mm)", fontsize=9, color=_MUTED)
    ax.set_ylabel(labels[1]+"  (mm)", fontsize=9, color=_MUTED)
    ax.xaxis.set_major_locator(MaxNLocator(7))
    ax.yaxis.set_major_locator(MaxNLocator(5))
    ax.set_axisbelow(True)
    ax.grid(color="#EDF2F5", linewidth=.5)


def _save(fig, output):
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, format="png")
    fig.clear()
    return output


def _surface(vertices, faces, normals, color_ids, width, height):
    """Rasterize projected triangles with a depth buffer, in bounded batches."""
    tri = vertices[faces].astype(np.float32)
    low = np.ceil(tri[:, :, :2].min(axis=1)).astype(int)
    high = np.floor(tri[:, :, :2].max(axis=1)).astype(int)
    span = high - low + 1
    a, b, c = tri[:, 0], tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]
    fn = np.cross(b, c)
    counts = np.where(np.abs(fn[:, 2]) > 1e-9, span[:, 0]*span[:, 1], 0)
    ends = np.cumsum(counts)
    z = np.full(width * height, -np.inf, dtype=np.float32)
    owner = np.full(z.size, -1, dtype=int)
    # Split by pixel budget rather than triangle count so large flat panels are cheap.
    for start in range(0, ends[-1], 250000):
        idx = np.arange(start, min(start + 250000, ends[-1]))
        t = np.searchsorted(ends, idx, side="right")
        local = idx - (ends[t]-counts[t])
        x = low[t, 0] + local % span[t, 0]
        y = low[t, 1] + local // span[t, 0]
        dx, dy = x-a[t, 0], y-a[t, 1]
        u = (dx*c[t, 1] - dy*c[t, 0]) / fn[t, 2]
        v = (dy*b[t, 0] - dx*b[t, 1]) / fn[t, 2]
        inside = (u >= -1e-6) & (v >= -1e-6) & (u+v <= 1.000001)
        pixel = (x+y*width)[inside]
        depth = (a[t, 2] + u*b[t, 2] + v*c[t, 2])[inside].astype(np.float32)
        np.maximum.at(z, pixel, depth)
        win = depth == z[pixel]
        owner[pixel[win]] = t[inside][win]

    hit = owner >= 0
    t = owner[hit]
    y, x = np.divmod(np.flatnonzero(hit), width)
    dx, dy = x-a[t, 0], y-a[t, 1]
    u = (dx*c[t, 1] - dy*c[t, 0]) / fn[t, 2]
    v = (dy*b[t, 0] - dx*b[t, 1]) / fn[t, 2]
    # Smooth organic surfaces but keep sharp folds and caps flat.
    flat = fn[t] / np.linalg.norm(fn[t], axis=1, keepdims=True)
    corners = normals[faces[t]]
    # Averaging normals across a cap edge can paint a false dent across a large triangle.
    sharp = np.einsum("ijk,ik->ij", corners, flat) < .94
    corners = np.where(sharp[..., None], flat[:, None, :], corners)
    n = np.einsum("ij,ijk->ik", np.column_stack((1-u-v, u, v)), corners)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    n[n[:, 2] < 0] *= -1
    key = np.maximum(n @ [-.53, .62, .58], 0.)
    rim = np.maximum(n @ [.82, .52, -.24], 0.)
    spec = np.maximum(n @ [-.3, .35, .887], 0.)**24
    base = np.asarray(PART_COLORS)[color_ids[t]]
    lit = base * (.60 + .47*key + .14*rim + .07*n[:, 1])[:, None]
    lit += (29*spec + 25*rim**3 + 12*(1-n[:, 2])**3)[:, None]
    # Shade recessed surfaces without treating the background as nearby geometry.
    mask = hit.reshape(height, width).astype(np.float32)
    depth = np.where(hit, z, 0.).reshape(height, width)
    for size in (5, 17, 45):
        mean = uniform_filter(depth, size) / np.maximum(uniform_filter(mask, size), .01)
        occlusion = np.clip((mean.ravel()[hit] - z[hit]) / size, 0., .38)
        lit *= 1. - .29*occlusion[:, None]
    rgba = np.zeros((z.size, 4), dtype=np.uint8)
    rgba[hit, :3] = np.clip(lit, 0, 255)
    rgba[hit, 3] = 255
    return rgba.reshape(height, width, 4)


def render_views(parts: dict[str, trimesh.Trimesh], output: Path, *, title: str = "Model review",
                 explode: dict[str, list[float]] | None = None) -> Path:
    """Save front, rear, side and oblique views. Only the oblique view uses offsets."""
    if not parts or any(m.is_empty for m in parts.values()):
        raise ValueError("Expected nonempty meshes")
    verts = np.vstack([m.vertices for m in parts.values()])
    normals = np.vstack([m.vertex_normals for m in parts.values()]).astype(np.float32)
    starts = np.cumsum([0]+[len(m.vertices) for m in parts.values()])
    faces = np.vstack([m.faces+i for m, i in zip(parts.values(), starts)])
    colors = np.repeat(np.arange(len(parts)) % len(PART_COLORS), [len(m.faces) for m in parts.values()])
    offsets = np.repeat([(explode or {}).get(name, [0,0,0]) for name in parts], np.diff(starts), axis=0)
    dims = "  ×  ".join(f"{d:.2f}" for d in np.ptp(verts, axis=0))
    fig, axes = _sheet(parts, title, "X / Y / Z     "+dims+" mm", 2, 2)
    directions = [
        ("Front", "+Z", "XY", [0, 0, 1]), ("Rear", "−Z", "XY", [0, 0, -1]),
        ("Side", "−Y", "XZ", [0, -1, 0]),
        ("Exploded view" if explode else "Oblique view", "Orthographic", "", [.48, -.62, .85]),
    ]
    width, height = 1360, 760
    for ax, (heading, direction, labels, camera) in zip(axes, directions):
        _axes(ax, heading, direction, labels)
        eye = np.asarray(camera) / np.linalg.norm(camera)
        right = np.cross([0,0,1] if labels == "XZ" else [0,1,0], eye)
        right /= np.linalg.norm(right)
        rotation = np.column_stack((right, np.cross(eye, right), eye))
        p = (verts if labels else verts+offsets) @ rotation
        center = (p.max(axis=0) + p.min(axis=0)) / 2
        scale = .9 / max(np.ptp(p[:,0])/width, np.ptp(p[:,1])/height)
        p = (p-center)*scale + [width/2, height/2, 0]
        rgba = _surface(p, faces, normals @ rotation, colors, width, height)
        img = Image.fromarray(rgba).resize((width//2, height//2), Image.Resampling.LANCZOS)
        x, y = center[:2]
        dx, dy = width/(2*scale), height/(2*scale)
        ax.imshow(img, extent=(x-dx, x+dx, y-dy, y+dy), origin="lower", zorder=1)
        if direction == "−Z":
            ax.xaxis.set_major_formatter(lambda value, _: f"{-value:g}" if value else "0")
    return _save(fig, output)


def render_section(parts: dict[str, trimesh.Trimesh], output: Path, *, axis: str = "y",
                   offset_mm: float = 0.0) -> Path:
    """Render actual plane intersections. Compound paths retain internal holes."""
    axis = axis.lower()
    if axis not in ("x", "y", "z") or not np.isfinite(offset_mm):
        raise ValueError("Use a finite plane offset and an x, y or z axis")
    index = "xyz".index(axis)
    normal = np.eye(3)[index]
    keep = [i for i in range(3) if i != index]
    labels = "XYZ".replace(axis.upper(), "")
    fig, (ax,) = _sheet(parts, "Section review", f"{axis.upper()} = {offset_mm:g} mm", 1, 1)
    _axes(ax, f"{labels[0]}–{labels[1]} section", "Equal axis scale", labels)
    found = False
    for i, part in enumerate(parts.values()):
        lines = trimesh.intersections.mesh_plane(part, normal, normal * offset_mm)
        if not len(lines):
            continue
        found = True
        color = np.array(PART_COLORS[i % len(PART_COLORS)]) / 255
        # Alternate winding at each nesting level so cavities stay open. No optional rtree.
        projected = lines[:, :, keep]
        loops = [p for p in trimesh.load_path(projected).polygons_closed if p is not None]
        rings = []
        for poly in loops:
            depth = sum(other.contains(poly) for other in loops if other is not poly)
            points = np.asarray(poly.exterior.coords)
            if poly.exterior.is_ccw == bool(depth % 2):
                points = points[::-1]
            rings.append(PlotPath(points, closed=True))
        if rings:
            ax.add_patch(PathPatch(PlotPath.make_compound_path(*rings), facecolor=color, edgecolor="none"))
        ax.add_collection(LineCollection(projected, colors=[color*.58], linewidths=.9))
    if not found:
        ax.text(.5, .5, "No intersections on this plane", transform=ax.transAxes, ha="center", color=_MUTED)
    bounds = np.vstack([m.bounds[:, keep] for m in parts.values()])
    ax.update_datalim(bounds)
    ax.autoscale_view()
    ax.set_aspect("equal", adjustable="datalim")
    return _save(fig, output)
