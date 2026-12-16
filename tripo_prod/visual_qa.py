"""Stage 7A: Visual QA comparison sheet (Clay + Zebra Stripes + Deviation Heatmap + Primitive Segmentation)."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Optional

import fast_simplification
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree
import trimesh

from .blender_backend import run_blender_qa_renders
from .config import OptimizationConfig
from .diagnostics import bounded_closest_distances, build_distance_proxy
from .primitives import PrimitiveModel


def _render_matplotlib_3d_panel(
    mesh: trimesh.Trimesh,
    face_colors: np.ndarray,
    title: str,
    out_png: Path,
    colorbar_label: Optional[str] = None,
    vmin: float = 0.0,
    vmax: float = 1.0,
    cmap_name: str = "coolwarm",
) -> None:
    """Fast complete-surface diagnostic plot via decimated proxy + nearest-centroid color transfer."""
    max_f = 5500
    n_f = len(mesh.faces)
    if n_f > max_f:
        v_s, f_s = fast_simplification.simplify(
            np.asarray(mesh.vertices, dtype=np.float64),
            np.asarray(mesh.faces, dtype=np.int64),
            target_count=max_f,
        )
        proxy = trimesh.Trimesh(vertices=v_s, faces=f_s, process=False)
        proxy.fix_normals()
        _, nearest_f = cKDTree(mesh.triangles_center).query(proxy.triangles_center, k=1)
        fc = np.asarray(face_colors[nearest_f], dtype=np.float64).copy()
        tris = proxy.vertices[proxy.faces]
        fn = proxy.face_normals
    else:
        proxy = mesh
        fc = np.asarray(face_colors, dtype=np.float64).copy()
        tris = mesh.vertices[mesh.faces]
        fn = mesh.face_normals

    # Subtle Lambertian directional shading so 3D planes & bevels read clearly without washing out colors
    light_dir = np.array([-0.45, -0.65, 0.61])
    light_dir /= np.linalg.norm(light_dir)
    shade = 0.58 + 0.42 * np.clip(fn @ light_dir, 0.0, 1.0)
    fc[:, :3] = np.clip(fc[:, :3] * shade[:, None], 0.0, 1.0)

    fig = plt.figure(figsize=(6.0, 5.5), dpi=140, facecolor="#F5F6F8")
    ax = fig.add_subplot(111, projection="3d", facecolor="#F5F6F8")
    coll = Poly3DCollection(tris, facecolors=fc, edgecolors="none", antialiased=False)
    ax.add_collection3d(coll)

    bmin, bmax = proxy.bounds
    center = 0.5 * (bmin + bmax)
    half = 0.55 * float(np.max(bmax - bmin))
    ax.set_xlim(center[0] - half, center[0] + half)
    ax.set_ylim(center[1] - half, center[1] + half)
    ax.set_zlim(center[2] - half, center[2] + half)
    ax.view_init(elev=24, azim=-128)
    ax.set_box_aspect([1, 1, 1])
    ax.set_axis_off()
    ax.set_title(title, fontsize=11, fontweight="bold", color="#1A1D23", pad=6)

    if colorbar_label:
        sm = plt.cm.ScalarMappable(cmap=plt.get_cmap(cmap_name), norm=plt.Normalize(vmin=vmin, vmax=vmax))
        sm.set_array([])
        cbar = fig.colorbar(sm, ax=ax, shrink=0.62, pad=0.04)
        cbar.set_label(colorbar_label, fontsize=8.5)

    plt.tight_layout(pad=0.6)
    fig.savefig(str(out_png), dpi=140)
    plt.close(fig)


def _render_cross_section_panel(mesh_mfg: trimesh.Trimesh, out_png: Path) -> None:
    """Render XZ mid-plane cross-section slice to visualize constant wall thickness & interior cavity."""
    fig, ax = plt.subplots(figsize=(6.0, 5.5), dpi=140, facecolor="#F5F6F8")
    ax.set_facecolor("#FFFFFF")
    y_mid = 0.5 * (mesh_mfg.bounds[0, 1] + mesh_mfg.bounds[1, 1])
    sec = mesh_mfg.section(plane_origin=[0.0, y_mid, 0.0], plane_normal=[0.0, 1.0, 0.0])
    if sec is not None:
        for entity in sec.entities:
            pts = sec.vertices[entity.points]
            ax.plot(pts[:, 0], pts[:, 2], color="#1D4ED8", linewidth=1.6)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle="--", alpha=0.35)
    ax.set_xlabel("X (mm)", fontsize=9)
    ax.set_ylabel("Z (mm)", fontsize=9)
    ax.set_title("Mid-Y Cross Section (Wall & Ground Seat)", fontsize=11, fontweight="bold", color="#1A1D23")
    plt.tight_layout(pad=0.8)
    fig.savefig(str(out_png), dpi=140)
    plt.close(fig)


def _render_smooth_clay_fallback(mesh: trimesh.Trimesh, out_png: Path) -> None:
    """Render high-density 2-light matte studio clay front-3/4 elevation when Blender QA render is disabled."""
    max_f = 22000
    if len(mesh.faces) > max_f:
        v_s, f_s = fast_simplification.simplify(
            np.asarray(mesh.vertices, dtype=np.float64),
            np.asarray(mesh.faces, dtype=np.int64),
            target_count=max_f,
            agg=4,
        )
        proxy = trimesh.Trimesh(vertices=v_s, faces=f_s, process=False)
        proxy.fix_normals()
    else:
        proxy = mesh

    tris = proxy.vertices[proxy.faces]
    fn = proxy.face_normals
    ldir1 = np.array([-0.42, -0.62, 0.66])
    ldir1 /= np.linalg.norm(ldir1)
    ldir2 = np.array([0.60, 0.30, 0.35])
    ldir2 /= np.linalg.norm(ldir2)
    shade = 0.36 + 0.48 * np.maximum(0.0, fn @ ldir1) + 0.22 * np.maximum(0.0, fn @ ldir2)
    base_rgb = np.array([0.82, 0.80, 0.77], dtype=np.float64)
    fc = np.ones((len(tris), 4), dtype=np.float64)
    fc[:, :3] = np.clip(base_rgb[None, :] * shade[:, None], 0.0, 1.0)

    fig = plt.figure(figsize=(6.0, 5.5), dpi=140, facecolor="#F5F6F8")
    ax = fig.add_subplot(111, projection="3d", facecolor="#F5F6F8")
    ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors="none", antialiased=False))
    bmin, bmax = proxy.bounds
    center = 0.5 * (bmin + bmax)
    half = 0.55 * float(np.max(bmax - bmin))
    ax.set_xlim(center[0] - half, center[0] + half)
    ax.set_ylim(center[1] - half, center[1] + half)
    ax.set_zlim(center[2] - half, center[2] + half)
    ax.view_init(elev=14, azim=-92)
    ax.set_box_aspect([1, 1, 1])
    ax.set_axis_off()
    ax.set_title("OPTIMIZED · Matte Clay Front View", fontsize=11, fontweight="bold", color="#1A1D23", pad=6)
    plt.tight_layout(pad=0.6)
    fig.savefig(str(out_png), dpi=140)
    plt.close(fig)


def generate_qa_comparison(
    raw_aligned_mesh: trimesh.Trimesh,
    opt_render_mesh: trimesh.Trimesh,
    opt_mfg_mesh: trimesh.Trimesh,
    prim_model: PrimitiveModel,
    out_dir: Path,
    config: OptimizationConfig,
    summary_lines: Optional[list[str]] = None,
) -> Dict[str, Any]:
    """Generate Blender Clay/Zebra comparison + Deviation Heatmap + Primitive Map -> qa_comparison.png."""
    qa_dir = out_dir / "_qa_frames"
    qa_dir.mkdir(parents=True, exist_ok=True)
    qa_out = out_dir / "qa_comparison.png"

    # 1. Exact/bounded surface-to-mesh Deviation Heatmap (single shared proxy avoids multi-minute R-tree on H3.5)
    n_eval = min(4000, max(1500, len(opt_render_mesh.faces) // 25))
    eval_pts, _ = trimesh.sample.sample_surface(opt_render_mesh, n_eval, seed=3)
    raw_ref = build_distance_proxy(raw_aligned_mesh, max_exact_faces=35000)
    dists = bounded_closest_distances(raw_ref, eval_pts, max_exact_faces=35000)

    vmax = float(max(np.percentile(dists, 98), 0.25))

    max_f = 5500
    if len(opt_render_mesh.faces) > max_f:
        v_s, f_s = fast_simplification.simplify(
            np.asarray(opt_render_mesh.vertices, dtype=np.float64),
            np.asarray(opt_render_mesh.faces, dtype=np.int64),
            target_count=max_f,
        )
        heat_proxy = trimesh.Trimesh(vertices=v_s, faces=f_s, process=False)
        heat_proxy.fix_normals()
    else:
        heat_proxy = opt_render_mesh

    proxy_dists = bounded_closest_distances(raw_ref, heat_proxy.triangles_center, max_exact_faces=35000)

    cmap = plt.get_cmap("inferno")
    dev_colors = cmap(np.clip(proxy_dists / vmax, 0.0, 1.0))
    dev_png = qa_dir / "diag_deviation.png"
    _render_matplotlib_3d_panel(
        heat_proxy,
        dev_colors,
        title=f"Geometry Fidelity Error (mean {np.mean(dists):.2f} mm, p95 {np.percentile(dists, 95):.2f} mm)",
        out_png=dev_png,
        colorbar_label="Exact Distance to Input (mm)",
        vmin=0.0,
        vmax=vmax,
        cmap_name="inferno",
    )

    # 2. Primitive Segmentation Map
    palette = {
        "plane": np.array([0.16, 0.44, 0.85, 1.0]),      # Blue
        "cylinder": np.array([0.10, 0.68, 0.42, 1.0]),   # Green
        "cone": np.array([0.92, 0.52, 0.12, 1.0]),       # Orange
        "sphere": np.array([0.92, 0.72, 0.12, 1.0]),     # Gold
        "freeform": np.array([0.55, 0.36, 0.78, 1.0]),   # Purple
    }
    seg_colors = np.zeros((len(opt_render_mesh.faces), 4), dtype=np.float64)
    for pid, p in prim_model.patches.items():
        seg_colors[p.face_indices] = palette.get(p.ptype, palette["freeform"])
    seg_png = qa_dir / "diag_primitives.png"
    _render_matplotlib_3d_panel(
        opt_render_mesh,
        seg_colors,
        title="Segmentation: Blue=Plane Green=Cyl Orange=Cone Purple=Freeform",
        out_png=seg_png,
    )

    # 3. Cross-section panel
    sec_png = qa_dir / "diag_section.png"
    _render_cross_section_panel(opt_mfg_mesh, sec_png)

    # 3b. Matte studio clay fallback when Blender QA render is off or unavailable
    clay_fallback_png: Optional[Path] = None
    if not config.qa_render:
        clay_fallback_png = qa_dir / "diag_opt_clay_front.png"
        _render_smooth_clay_fallback(opt_render_mesh, clay_fallback_png)

    # 4. Blender Clay & Zebra Renders (if enabled)
    blender_imgs: Dict[str, Path] = {}
    if config.qa_render and config.use_blender and Path(config.blender_exe).exists():
        raw_stl = qa_dir / "_raw_aligned.stl"
        opt_stl = qa_dir / "_opt_render.stl"
        raw_aligned_mesh.export(str(raw_stl))
        opt_render_mesh.export(str(opt_stl))
        try:
            blender_imgs = run_blender_qa_renders(
                blender_exe=config.blender_exe,
                raw_stl_mm=raw_stl,
                opt_stl_mm=opt_stl,
                out_dir=qa_dir,
                crease_angle_deg=config.crease_angle_deg,
                resolution=768,
                samples=24,
            )
        finally:
            for tmp in (raw_stl, opt_stl):
                try:
                    tmp.unlink()
                except OSError:
                    pass

    # 5. Compose labeled qa_comparison.png sheet
    tile_w, tile_h = 540, 540
    header_h = 110
    rows = []

    def load_tile(p: Optional[Path], label: str) -> Image.Image:
        if p and p.exists():
            im = Image.open(p).convert("RGB").resize((tile_w, tile_h), Image.Resampling.LANCZOS)
        else:
            im = Image.new("RGB", (tile_w, tile_h), (240, 242, 245))
        draw = ImageDraw.Draw(im)
        draw.rectangle([8, 8, tile_w - 8, 38], fill=(24, 28, 36))
        draw.text((18, 16), label, fill=(248, 250, 252))
        return im

    if blender_imgs:
        rows.append([
            load_tile(blender_imgs.get("raw_clay_front34"), "RAW Tripo · Clay 3/4 Front"),
            load_tile(blender_imgs.get("opt_clay_front34"), "OPTIMIZED · Clay 3/4 Front"),
            load_tile(blender_imgs.get("raw_zebra_front34"), "RAW Tripo · Zebra Stripes 3/4"),
            load_tile(blender_imgs.get("opt_zebra_front34"), "OPTIMIZED · Zebra Stripes 3/4"),
        ])
        rows.append([
            load_tile(blender_imgs.get("raw_clay_rear34"), "RAW Tripo · Clay 3/4 Rear"),
            load_tile(blender_imgs.get("opt_clay_rear34"), "OPTIMIZED · Clay 3/4 Rear"),
            load_tile(blender_imgs.get("raw_zebra_side"), "RAW Tripo · Zebra Side"),
            load_tile(blender_imgs.get("opt_zebra_side"), "OPTIMIZED · Zebra Side"),
        ])

    opt_front_img = blender_imgs.get("opt_clay_front") if blender_imgs else clay_fallback_png
    if opt_front_img is None:
        clay_fallback_png = qa_dir / "diag_opt_clay_front.png"
        _render_smooth_clay_fallback(opt_render_mesh, clay_fallback_png)
        opt_front_img = clay_fallback_png

    rows.append([
        load_tile(dev_png, "Fidelity Error Heatmap (mm)"),
        load_tile(seg_png, "Primitive Decomposition"),
        load_tile(sec_png, "Manufacturing Mid-Y Section"),
        load_tile(opt_front_img, "OPTIMIZED · Front Elevation"),
    ])

    cols = 4
    canvas = Image.new("RGB", (cols * tile_w, header_h + len(rows) * tile_h), (245, 246, 248))
    cdraw = ImageDraw.Draw(canvas)
    cdraw.rectangle([0, 0, canvas.width, header_h], fill=(20, 24, 31))
    cdraw.text((24, 18), "TRIPO-PROD-OPTIMIZER :: VISUAL & GEOMETRIC QA REPORT", fill=(255, 255, 255))
    if summary_lines:
        y = 46
        for line in summary_lines[:3]:
            cdraw.text((24, y), line, fill=(203, 213, 225))
            y += 20

    for r_i, row in enumerate(rows):
        for c_i, tile in enumerate(row):
            canvas.paste(tile, (c_i * tile_w, header_h + r_i * tile_h))

    canvas.save(str(qa_out), quality=95)
    return {
        "qa_comparison_png": str(qa_out),
        "deviation_mean_mm": float(np.mean(dists)),
        "deviation_p95_mm": float(np.percentile(dists, 95)),
        "blender_qa_rendered": bool(blender_imgs),
    }
