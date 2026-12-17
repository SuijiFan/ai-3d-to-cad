"""Trace fixed-area topography from the source Tripo geometry to printed-part STL files."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh


ROOT = Path("benchmark_out/real_stress_v11")
DESIGN = Path("benchmark_out/design_v2")
PRODUCTS = {"dac": ("10_desktop_dac_controller", "04-dac"),
            "console": ("13_handheld_gaming_console", "02-x1c")}


HISTORICAL = "1237f6df2042eccff6355c5d210ecba7079abaee"
PRIMITIVES_SHA256 = "36cf0425b1130738b32480959d96adccd94fcbf8dc6afcf7d198596e74ab002d"
CACHE = Path("benchmark_out/resurface_dev/forensics")


def _historical():
    """Run only the pinned original fitter, never the replacement installed in tripo_prod."""
    import importlib.util
    import subprocess
    import sys

    CACHE.mkdir(parents=True, exist_ok=True)
    path = CACHE / "primitives_v11.py"
    if not path.exists():
        data = subprocess.check_output(["git", "show", HISTORICAL+":tripo_prod/primitives.py"])
        path.write_bytes(data)
    if hashlib.sha256(path.read_bytes()).hexdigest() != PRIMITIVES_SHA256:
        raise ValueError("Unexpected historical primitive fitter")
    ref = importlib.util.spec_from_file_location("tripo_prod._primitives_v11", path)
    module = importlib.util.module_from_spec(ref)
    sys.modules[ref.name] = module
    ref.loader.exec_module(module)
    return module


def _read(path):
    return json.loads(path.read_bytes())


def _path(key, after=True):
    name = PRODUCTS[key][0]
    return ROOT / ("stress_runs_v11_after" if after else "stress_runs_v11") / name / "track_a_optimize"


def _write(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def _matrix(report):
    return np.asarray(report["stage2_alignment"]["align_matrix"]) @ report["stage1_preprocess"]["raw_to_work_matrix"]


def replay(key, cache):
    """Recreate stages 1..4 for attribution. The archived MFG STL remains the comparison target."""
    from tripo_prod.alignment import align_and_symmetrize
    from tripo_prod.config import OptimizationConfig
    from tripo_prod.denoising import denoise_hybrid
    from tripo_prod.preprocess import load_and_preprocess
    fit_and_regularize_primitives = _historical().fit_and_regularize_primitives

    report = _read(_path(key) / "report.json")
    mode = report["resolved_mode"]
    cfg = OptimizationConfig(**report["config"])
    cache.mkdir(exist_ok=True, parents=True)
    raw = ROOT / "tripo_inputs" / (PRODUCTS[key][0]+".glb")
    work, details = load_and_preprocess(raw, cfg)
    np.savez(cache/"work.npz", vertices=work.vertices, faces=work.faces)
    print(key, "preprocessed", len(work.faces), flush=True)
    align, info = align_and_symmetrize(work, cfg, resolved_mode=mode)
    correction = cfg.target_max_dim_mm / align.extents.max()
    if abs(correction - 1) > 1e-4:
        align.apply_scale(correction)
        align.apply_translation([0., 0., -align.bounds[0, 2]])
    np.savez(cache/"align.npz", vertices=align.vertices, faces=align.faces)
    print(key, "align", correction, info["align_matrix"], flush=True)
    denoise, meta3 = denoise_hybrid(align, cfg, resolved_mode=mode, source_profile=report["tripo_35"]["source_profile"])
    np.savez(cache/"denoise.npz", vertices=denoise.vertices, faces=denoise.faces)
    print(key, "denoise", meta3["nni_deg_rms_after"], flush=True)
    fitted, patches, meta4 = fit_and_regularize_primitives(denoise, cfg,
                                has_x_sym=info["symmetry_enforced"], resolved_mode=mode)
    correction2 = cfg.target_max_dim_mm / fitted.extents.max()
    if abs(correction2 - 1) > 1e-4:
        fitted.apply_scale(correction2)
        fitted.apply_translation([0., 0., -fitted.bounds[0, 2]])
    np.savez(cache/"fit.npz", vertices=fitted.vertices, faces=fitted.faces, labels=patches.face_patch_ids)
    print(key, "fit", correction2, meta4["plane_rms_after_mm"], flush=True)
    _write(cache/"stages.json", dict(work_faces=len(work.faces), alignment=info, denoise=meta3, fit=meta4,
                                     scale_after_alignment=correction, scale_after_fit=correction2))

STEP = .2


def grid(key):
    w, h = (85, 66) if key == "dac" else (120, 57)
    return np.arange(-w, w, STEP)+STEP/2, np.arange(-h, h, STEP)+STEP/2


def heights(key, vertices, faces):
    """Intersect one common vertical ray grid with the original triangles, retaining both sides."""
    xs, ys = grid(key)
    top = np.full((len(ys), len(xs)), -np.inf)
    bottom = -top
    uv = (vertices[:, :2] - [xs[0], ys[0]]) / STEP
    for start in range(0, len(faces), 12000):
        f = faces[start:start+12000]
        xy = uv[f]
        lo = np.maximum(np.ceil(xy.min(axis=1)).astype(int), 0)
        hi = np.minimum(np.floor(xy.max(axis=1)).astype(int), [len(xs)-1, len(ys)-1])
        count = np.maximum(hi-lo+1, 0)
        num = count[:, 0]*count[:, 1]
        ids = np.repeat(np.arange(len(f)), num)
        if not len(ids):
            continue
        y, x = np.divmod(np.arange(len(ids))-(np.cumsum(num)-num)[ids], count[ids, 0])
        x += lo[ids, 0]
        y += lo[ids, 1]
        a, b, c = xy[ids].transpose(1, 2, 0)
        bx, by = b-a
        cx, cy = c-a
        dx, dy = x-a[0], y-a[1]
        det = bx*cy-cx*by
        with np.errstate(divide="ignore", invalid="ignore"):
            sb, sc = (dx*cy-cx*dy)/det, (bx*dy-dx*by)/det
            valid = (sb >= -1e-9) & (sc >= -1e-9) & (sb+sc <= 1+1e-9)
        z0,z1,z2 = vertices[f[ids[valid]], 2].T
        z = z0+sb[valid]*(z1-z0)+sc[valid]*(z2-z0)
        ij = y[valid], x[valid]
        np.maximum.at(top, ij, z)
        np.minimum.at(bottom, ij, z)
    top[~np.isfinite(top)] = np.nan
    bottom[~np.isfinite(bottom)] = np.nan
    return np.stack([top, bottom])


def _measure(key, stage, path, cache, matrix=None):
    if path.suffix == ".npz":
        with np.load(path) as obj:
            v, f = obj["vertices"], obj["faces"]
    elif path.is_dir():
        mesh = trimesh.util.concatenate([trimesh.load_mesh(p, process=False) for p in sorted(path.glob("*.stl"))])
        v, f = mesh.vertices, mesh.faces
    else:
        mesh = trimesh.load_mesh(path, skip_materials=True, process=False)
        v, f = mesh.vertices, mesh.faces
    if matrix is not None:
        v = trimesh.transform_points(v, matrix)
    h = heights(key, np.asarray(v, dtype=float), np.asarray(f))
    np.save(cache/(stage+".npy"), h)
    print(key, stage, len(f), np.isfinite(h[0]).sum(), flush=True)
    return int(len(f))


def ablate(key, cache):
    """Change only geometric regularization for an explanatory control experiment."""
    from unittest.mock import patch
    primitives = _historical()
    from tripo_prod.config import OptimizationConfig

    r = _read(_path(key)/"report.json")
    cfg = OptimizationConfig(**r["config"])
    ins = _read(DESIGN/key/"inspection.json")
    T = np.array(ins["source_to_mm"])
    with np.load(cache/"denoise.npz") as m:
        mesh = trimesh.Trimesh(m["vertices"], m["faces"], process=False)
    with patch.object(primitives, "_apply_globfit", return_value={}):
        fit, model, details = primitives.fit_and_regularize_primitives(
            mesh, cfg, has_x_sym=False, resolved_mode=r["resolved_mode"])
    np.savez(cache/"no_global.npz", vertices=fit.vertices, faces=fit.faces)
    v = trimesh.transform_points(mesh.vertices,T)
    rows = []
    for p in model.patches.values():
        if p.ptype == "freeform":
            continue
        pts = v[np.unique(mesh.faces[p.face_indices])]
        rows.append(dict(label=int(p.patch_id), kind=p.ptype, count=len(pts),
                         bounds=[pts.min(axis=0).tolist(),pts.max(axis=0).tolist()],
                         radius_mm=float(p.params.get("radius",0)), rms_mm=float(p.rms_before)))
    # Rerun just the directional constraints on the ablation's labels after measuring it.
    def direction(p):
        return p.params.get("normal" if p.ptype == "plane" else "axis")

    for entry in rows:
        axis = direction(model.patches[entry["label"]])
        if axis is not None:
            entry["before_direction"] = axis.tolist()
    primitives._apply_globfit(model.patches, mesh, cfg, has_x_sym=False)
    for entry in rows:
        if "before_direction" in entry:
            axis = direction(model.patches[entry["label"]])
            entry["after_direction"] = axis.tolist()
            cosine = np.dot(entry["before_direction"], axis)
            entry["rotation_deg"] = float(np.rad2deg(np.arccos(np.clip(cosine, -1, 1))))
    _write(cache/"no_global.json", dict(analysis=details, patches=rows))
    print(key, details["plane_rms_after_mm"], flush=True)


def _register(key, cache, folder):
    """Remove a manufacturing Z seating translation using repeated XY vertices."""
    from scipy.spatial import cKDTree

    reference = _matrix(_read(_path(key)/"report.json"))
    source = _matrix(_read(folder/"report.json"))
    if not np.allclose(reference[:3, :3], source[:3, :3], rtol=1e-5, atol=1e-4):
        raise ValueError("Expected unchanged scale and orientation")
    file = folder / (PRODUCTS[key][0]+"_mfg.stl")
    m = trimesh.load_mesh(file)
    with np.load(cache/"denoise.npz") as pack:
        v = pack["vertices"]
    shift = reference[:3, 3]-source[:3, 3]
    points = m.vertices+shift
    d, idx = cKDTree(v[:, :2]).query(points[:, :2])
    delta = points[:, 2]-v[idx, 2]
    match = d < 2e-5
    if match.sum() > 200:
        dz = np.median(delta[match])
        match &= abs(delta-dz)<.0001
    exact = match.sum() > 200
    if not exact:
        # Older alternative runs can rescale the entire mesh after fitting.
        match = d < .08
        if match.sum() < 200:
            raise ValueError("Insufficient XY controls for Z registration")
        bins, counts = np.unique(np.round(delta[match], 2), return_counts=True)
        match &= abs(delta-bins[counts.argmax()])<.02
    if match.sum() < 200:
        raise ValueError("Insufficient controls agreeing on a Z translation")
    dz = float(np.median(delta[match]))
    shift[2] -= dz
    return trimesh.transformations.translation_matrix(shift), dict(
        control_count=int(match.sum()), exact_xy=bool(exact), applied_shift_mm=shift.tolist(),
        p95_abs_z_mm=float(np.percentile(abs(delta[match]-dz),95)),
        p95_xy_mm=float(np.percentile(d[match],95)), sha256=hashlib.sha256(file.read_bytes()).hexdigest())


def scan(key, cache):
    name, job = PRODUCTS[key]
    ins = _read(DESIGN/key/"inspection.json")
    after = _read(_path(key)/"report.json")
    T = np.array(ins["source_to_mm"])
    glb = T @ _matrix(after)
    mesh = DESIGN/key/"model.npz"
    if mesh.read_bytes() != (DESIGN/"交付"/key/"model.npz").read_bytes():
        raise ValueError("Working mesh differs from delivered inspection")
    counts, registration = {}, {}
    for label, folder in [("baseline", _path(key, False)), ("after", _path(key))]:
        move, registration[label] = _register(key, cache, folder)
        counts[label] = _measure(key, label, folder/(name+"_mfg.stl"), cache, T @ move)
    if registration["after"]["sha256"] != ins["source_sha256"]:
        raise ValueError("Wrong manufacturing file")
    array_map = T @ move @ np.linalg.inv(T)
    sources = [
        ("raw", ROOT/"tripo_inputs"/(name+".glb"), glb),
        ("work", cache/"work.npz", T @ after["stage2_alignment"]["align_matrix"]),
        ("align", cache/"align.npz", T),
        ("denoise", cache/"denoise.npz", T),
        ("fit", cache/"fit.npz", T),
        ("no_global", cache/"no_global.npz", T),
        ("inspection", mesh, array_map),
        ("split", DESIGN/"交付"/job/"parts", array_map)]
    for s, path, matrix in sources:
        counts[s] = _measure(key, s, path, cache, matrix)
    record = dict(faces=counts, raw_to_design_mm=glb.tolist(), registration=registration)
    _write(cache/"scan.json", record)
    return record

REGIONS = {
    "dac": {"panel": (-66, 66, 31, 44), "lower": (-68, 65, -47, -30),
            "dial_main": (24, 43, -11, 12), "dial_left": (-54, -48, -7, -1),
            "dial_middle": (-22, -16, -7, -1), "back": (-60, 60, -25, 25)},
    "console": {"display": (-59, 59, -28, 34), "inner_bezel": (-45, 45, 40, 43),
                "left_stick": (-93, -88, 19, 24), "key": (77, 81, 19, 23),
                "back": (-50, 50, -20, 20)}}
ORDER = ["raw", "work", "align", "denoise", "no_global", "fit", "baseline", "after", "inspection", "split", "new"]


def _slab(key, h, box):
    xs, ys = grid(key)
    a, b, c, d = box
    return h[(ys >= c) & (ys < d)][:, (xs >= a) & (xs < b)]


def _residual(values):
    y, x = np.indices(values.shape)
    z = values.ravel()
    if not np.isfinite(z).all():
        raise ValueError("Missing surface rays in a fixed measurement area")
    design = np.column_stack([x.ravel(), y.ravel(), np.ones_like(z)])
    return (z-design @ np.linalg.lstsq(design, z, rcond=None)[0]).reshape(values.shape)


def _steps(key, h):
    if key == "dac":
        panel = _slab(key, h, (-66, 66, 31, 44))
        low = _slab(key, h, (-66, 66, -44, -31))
        # Interpolate the plane between the two unobstructed strips at each dial.
        row = {}
        for name, box in REGIONS[key].items():
            if name.startswith("dial_"):
                a, b, c, d = box
                top = _slab(key, h, box)
                fraction = ((c+d)/2+37.5)/75
                seat = (1-fraction)*np.median(low) + fraction*np.median(panel)
                row[name+"_height_mm"] = float(np.median(top)-seat)
        return row
    bands = [_slab(key, h, (-45, 45, a, b)) for a,b in [(35,38), (40,43), (44.9,45.7)]]
    screen, inner, outer = [np.median(v, axis=0) for v in bands]
    return dict(screen_to_inner_mm=float(np.median(inner-screen)),
                inner_to_outer_mm=float(np.median(outer-inner)),
                either_step_reversed=int(np.count_nonzero((inner<=screen) | (outer<=inner))),
                profiles=len(screen))


def evaluate(key, cache, counts):
    raw = np.load(cache/"raw.npy")
    summary = {}
    for stage in ORDER:
        if stage not in counts:
            continue
        h = np.load(cache/(stage+".npy"))
        areas = {}
        for name, box in REGIONS[key].items():
            i = int(name == "back")
            local = _slab(key, h[i], box)
            delta = local - _slab(key, raw[i], box)
            ripple = _residual(local)
            areas[name] = dict(samples=local.size, mean_z_mm=float(np.mean(local)),
                               detrended_rms_um=float(1000*np.std(ripple)),
                               range_um=float(1000*np.ptp(ripple)),
                               p95_abs_delta_mm=float(np.percentile(abs(delta),95)))
        summary[stage] = dict(faces=counts[stage], regions=areas, steps=_steps(key, h[0]))
    return summary


def _publish(key, out, cache, record):
    """Compare the same area on the same color scale and actual section heights."""
    from matplotlib.figure import Figure

    rows = record["stages"]
    dac = key == "dac"
    region = "panel" if dac else "display"
    roi = REGIONS[key][region]
    bound = 160 if dac else 20
    labels = {"raw": "Tripo GLB", "no_global": "Local fit only", "after": "Old MFG",
              "split": "Old split", "new": "New MFG"}
    stages = ["raw", "after", "new" if "new" in rows else "no_global", "split"]
    fig = Figure(figsize=(11, 6.8), layout="constrained")
    fig.suptitle(("DAC panel" if dac else "Console display") + "    /    Plane residuals in µm", size=15)
    axes = fig.add_gridspec(3, 2, height_ratios=[1, 1, 1.3])
    maps, section = [], fig.add_subplot(axes[2, :])
    xs, ys = grid(key)
    for i, stage in enumerate(stages):
        ax = fig.add_subplot(axes[i//2, i%2])
        maps.append(ax)
        h = np.load(cache/(stage+".npy"))[0]
        z = 1000*_residual(_slab(key, h, roi))
        im = ax.imshow(z, extent=roi, origin="lower", vmin=-bound, vmax=bound,
                       cmap="RdBu_r", interpolation="nearest", aspect="auto")
        ax.set_title(f"{labels[stage]}     RMS {np.std(z):.2f} µm", fontsize=11, loc="left")
        ax.tick_params(labelsize=8)
        if dac:
            pos = (xs >= -65) & (xs <= -6)
            x, y = xs[pos], h[np.argmin(abs(ys+3.9)), pos]
        else:
            pos = (ys >= 33) & (ys < 46.5)
            x, y = ys[pos], h[pos, np.argmin(abs(xs-.1))]
        section.plot(x, y, label=labels[stage], color=["#102036","#c34a16","#06796f","#7661be"][i],
                     linestyle=["-", "-", "--", ":"][i], linewidth=[3.5,2.2,2,1.7][i])
    fig.colorbar(im, ax=maps, extend="both", fraction=.03)
    section.set_xlabel("X at Y = −3.9 mm" if dac else "Y at X = 0.1 mm")
    section.set_ylabel("Z  (mm)")
    section.legend(ncol=4, loc="upper center", bbox_to_anchor=(.5,1.24), frameon=False)
    section.grid(alpha=.18)
    fig.savefig(out/(key+".png"), dpi=140)

    metric = "dial_left_height_mm" if dac else "screen_to_inner_mm"
    metric2 = "dial_middle_height_mm" if dac else "inner_to_outer_mm"
    names = {"raw": "原始 GLB", "work": "预处理", "align": "对齐", "denoise": "降噪",
             "fit": "旧几何投影", "after": "旧制造网格", "inspection": "旧分件工作网格", "split": "旧分件回装",
             "no_global": "对照 · 关闭全局规整", "baseline": "对照 · 较早 v11", "new": "新版制造网格"}
    header = "左旋钮高度 mm | 中旋钮高度 mm" if dac else "屏幕至内圈 mm | 内圈至外圈 mm"
    lines = ["# " + ("DAC 面板与旋钮" if dac else "掌机屏幕与边框") + "的同位复测", "",
             f"![表面起伏与截面]({key}.png)", "",
             f"测区 X 为 {roi[0]} 至 {roi[1]} mm，Y 为 {roi[2]} 至 {roi[3]} mm。网格间隔 0.2 mm。"
             "上图按相同色标展示各测区扣除最小二乘平面后的高度，横纵轴均为毫米，显示比例不同。"
             "RMS 含设计曲率，不能当作打印实物粗糙度。下图按配准后的实际高度绘制。", "",
             f"| 阶段 | 去平面 RMS µm | 相对原始高度差绝对值 P95 mm | {header} |", "|---|---:|---:|---:|---:|"]
    for stage, name in names.items():
        if stage in rows:
            a = rows[stage]["regions"][region]
            b = rows[stage]["steps"]
            lines.append(f"| {name} | {a['detrended_rms_um']:.3f} | {a['p95_abs_delta_mm']:.5f} | "
                         f"{b[metric]:.4f} | {b[metric2]:.4f} |")
    lines += ["", "两行对照为独立分支。旧制造网格来自 v11_after，旧分件工作网格及回装分件沿用其配准。"
              "较早 v11 的近邻配准只适合检查明显形变。校准依据和文件散列见"
              f"[复测数据]({key}.json)。", ""]
    if dac:
        lines.append("面板法线、主旋钮顶面法线及其柱面轴线被旧版按 4.5° 角容差合并为同一方向，"
                     "面板法线偏转 0.716°。可查数据中的第 8、15、17 号面片。"
                     "旋钮高度取顶面中心测区中位数与上下空白条带内插基准之差。"
                     "关闭全局规整后面板起伏消失大半，两个小旋钮仍增高约 1.63 mm。"
                     "这两处均被局部投影拟合为半径约 9.53 mm 的球面。")
    else:
        lines.append("沿 X 取 450 条剖面。各剖面按 Y 的 35–38、40–43、44.9–45.7 mm 三个区间取高度中位数，"
                     "表中列出相邻两区高差的中位数。旧制造网格至工作网格的简化增加了屏幕起伏，"
                     "分件后该测区未见进一步恶化。")
        lines.append("出现任一台阶反向或消失的剖面数为" + "，".join(
            f"{names[k]} {rows[k]['steps']['either_step_reversed']}/450" for k in ("raw","after","split","new") if k in rows) + "。")
    (out/(key+".md")).write_text("\n".join(lines)+"\n", encoding="utf-8")


def run(key, out, new_root=None, rebuild=False):
    cache = CACHE/key
    if rebuild or not (cache/"scan.json").exists():
        replay(key, cache)
        ablate(key, cache)
        record = scan(key, cache)
    else:
        record = _read(cache/"scan.json")
    if new_root is not None:
        name = PRODUCTS[key][0]
        folder = new_root/name[:2]
        move, reg = _register(key, cache, folder)
        T = np.asarray(_read(DESIGN/key/"inspection.json")["source_to_mm"])
        record["registration"]["new"] = reg
        record["faces"]["new"] = _measure(key, "new", folder/(name+"_mfg.stl"), cache, T @ move)
    old = _read(_path(key)/"report.json")
    meta = _read(cache/"stages.json")
    if (meta["work_faces"] != old["stage1_preprocess"]["working_faces"]
            or not np.allclose(old["stage2_alignment"]["align_matrix"],meta["alignment"]["align_matrix"])
            or not np.isclose(old["stage3_denoising"]["nni_deg_rms_after"], meta["denoise"]["nni_deg_rms_after"])
            or not np.isclose(old["stage4_primitives"]["plane_rms_after_mm"], meta["fit"]["plane_rms_after_mm"])):
        raise ValueError("Recreated intermediate meshes disagree with historical diagnostics")
    row = evaluate(key, cache, record.pop("faces"))
    record.update(stages=row, xy_regions_mm=REGIONS[key], grid_step_mm=STEP, historical_commit=HISTORICAL,
                  primitives_sha256=PRIMITIVES_SHA256, source_glb=PRODUCTS[key][0]+".glb",
                  fit_patches=_read(cache/"no_global.json")["patches"])
    out.mkdir(exist_ok=True, parents=True)
    _write(out/(key+".json"), record)
    _publish(key, out, cache, record)
    for stage, metrics in row.items():
        region = "panel" if key == "dac" else "display"
        print(key, stage, round(metrics["regions"][region]["detrended_rms_um"],3), metrics["steps"])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", type=Path, default=Path("benchmark_out/resurface/forensics"))
    cli.add_argument("--new-root", type=Path, help="Parent of 10/ and 13/, containing report.json and *_mfg.stl")
    cli.add_argument("--only", choices=PRODUCTS)
    cli.add_argument("--rebuild", action="store_true", help="Replay the pinned historical fitter from raw inputs")
    args = cli.parse_args()
    for product in ([args.only] if args.only else PRODUCTS):
        run(product, args.out, args.new_root, args.rebuild)
