"""Verify port fidelity and finite straight-probe clearance without the fitting code."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import shapely
import trimesh
import vtk
from scipy.optimize import linear_sum_assignment
from scipy.stats import qmc
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

BASE = Path("benchmark_out/resurface/revolve")
NAMES = ("foot", "crown", "offset")
REGIONS = {"foot": (20, 24), "crown": (14, 18), "offset": (8, 12)}
HALF_LENGTH = 16.
STEP_MM = .1
SEED = 249817


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_model(folder, raw=False):
    audit = json.loads((folder/"audit.json").read_text(encoding="utf8"))
    name = "raw.stl" if raw else "parts/diffuser.stl"
    path = folder / name
    sha = digest(path)
    if sha != audit["sha256"][name]:
        raise ValueError(f"STL checksum mismatch for {path}")
    mesh = trimesh.load_mesh(path)
    if not (mesh.is_volume and mesh.body_count == 1 and mesh.euler_number == -2):
        raise ValueError(f"Expected a closed three-port body at {path}")
    return mesh, {"sha256": sha, "path": path.as_posix(), "faces": len(mesh.faces)}, audit


def polydata(mesh):
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.ascontiguousarray(mesh.vertices), deep=True))
    cells = vtk.vtkCellArray()
    cells.SetData(3, numpy_to_vtkIdTypeArray(np.ascontiguousarray(mesh.faces.ravel()), deep=True))
    data = vtk.vtkPolyData()
    data.SetPoints(pts)
    data.SetPolys(cells)
    return data


def sample(mesh, seed, center=None, radius=None):
    # Sample complete triangles with area weights. For local samples, cull
    # only disjoint bounding boxes and then trim the actual points to the ball.
    ids = np.arange(len(mesh.faces))
    if center is not None:
        tri = mesh.triangles
        ids = ids[((tri.min(axis=1) <= center+radius) & (tri.max(axis=1) >= center-radius)).all(axis=1)]
    cdf = np.cumsum(mesh.area_faces[ids])
    if not len(cdf):
        raise ValueError("Empty local patch")
    u, v, w = qmc.Sobol(3, scramble=True, seed=seed).random_base2(17 if center is None else 16).T
    face = ids[np.searchsorted(cdf, u*cdf[-1])]
    weights = np.stack((1-np.sqrt(v), np.sqrt(v)*(1-w), np.sqrt(v)*w), axis=1)
    p = np.einsum("ij,ijk->ik", weights, mesh.triangles[face])
    if center is not None:
        keep = np.linalg.norm(p-center, axis=1) <= radius
        p, face = p[keep], face[keep]
    if len(p) < 1024:
        raise ValueError("Insufficient surface coverage")
    # A fixed normal-facing test selects a separate outer-skin diagnostic.
    radial = p - [0., 0., 80.]
    outer = np.einsum("ij,ij->i", mesh.face_normals[face], radial) > .35*np.linalg.norm(radial, axis=1)
    return p, outer


def stats(points, d):
    result = dict(zip(("p50_mm", "p95_mm", "p99_mm", "max_mm"), np.percentile(d, (50, 95, 99, 100))))
    return dict(result, count=len(d), rms_mm=float(np.sqrt(np.mean(d**2))),
                max_at_mm=points[d.argmax()].tolist())


def distances(source, target, ports):
    # Independent from the reconstruction module's RNG and nearest-cell code.
    metric = vtk.vtkImplicitPolyDataDistance()
    metric.SetInput(polydata(target))
    result = {}
    regions = [("whole", None, None)]
    for name, port in ports.items():
        for r in REGIONS[name]:
            regions.append((f"{name}_r{r}", np.array(port["center_mm"]), r))
    for i, (key, center, radius) in enumerate(regions):
        p, outer = sample(source, SEED + i, center, radius)
        buf = vtk.vtkDoubleArray()
        buf.SetNumberOfTuples(len(p))
        metric.EvaluateFunction(numpy_to_vtk(np.ascontiguousarray(p)), buf)
        d = np.abs(vtk_to_numpy(buf))
        result[key] = {"all": stats(p, d), "outward": stats(p[outer], d[outer])}
    return result


def frame(port):
    z = np.array(port["axis"], dtype=float)
    z /= np.linalg.norm(z)
    x = np.cross(z, np.eye(3)[np.argmin(abs(z))])
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(z, x), z))


def local_shape(mesh, port, datum):
    basis = frame(port)
    anchor = np.array(datum["center_mm"])
    # Use the closest point on the selected line to the old center as Z=0.
    center = np.array(port["center_mm"])
    center += basis[:, 2] * ((anchor-center) @ basis[:, 2])
    verts = (mesh.vertices-center) @ basis
    tri = verts[mesh.faces]
    bound = [datum["diameter_mm"]/2 + 6]*2 + [HALF_LENGTH]
    window = ((tri.min(axis=1) <= bound) & (-tri.max(axis=1) <= bound)).all(axis=1)
    surface = trimesh.Trimesh(verts, mesh.faces[window], process=False)
    surface.remove_unreferenced_vertices()
    return surface, center


def projected_radius(surface):
    # A triangle intersecting the finite open cylinder projects onto its
    # circular cross section after clipping it to the two end planes.
    clipped = trimesh.intersections.slice_mesh_plane(
        surface, [[0, 0, 1], [0, 0, -1]], [[0, 0, -HALF_LENGTH], [0, 0, HALF_LENGTH]])
    footprints = shapely.polygons(clipped.triangles[:, :, :2])
    return float(shapely.distance(footprints, shapely.Point(0., 0.)).min())


def radial_scan(surface, radius):
    locator = vtk.vtkStaticCellLocator()
    locator.SetDataSet(polydata(surface))
    locator.BuildLocator()
    t, sub, idx = vtk.reference(0.), vtk.reference(0), vtk.reference(0)
    x, pc = [0.]*3, [0.]*3
    az = np.deg2rad(np.arange(0., 360., 2.))
    rays = np.stack((radius*np.cos(az), radius*np.sin(az)), axis=1).tolist()
    z = np.linspace(-HALF_LENGTH, HALF_LENGTH, round(2*HALF_LENGTH/STEP_MM)+1)
    d = np.full((len(z), len(rays)), np.inf)
    for i, depth in enumerate(z):
        start = [0., 0., depth]
        for j, (a, b) in enumerate(rays):
            if locator.IntersectWithLine(start, [a, b, depth], 1e-8, t, x, pc, sub, idx):
                d[i, j] = radius*float(t)
    return z, d


def support(z, d, radius, limit):
    fractions = ((d >= radius) & (d <= radius+.2)).mean(axis=1)
    good = fractions >= .90
    runs = np.flatnonzero(np.diff(np.r_[False, good, False])).reshape(-1, 2)
    interval, length = None, 0.
    if len(runs):
        start, end = max(runs, key=lambda pair: pair[1]-pair[0])
        interval = [z[start], z[end-1]]
        length = interval[1]-interval[0]
    return {"probe_diameter_mm": float(2*radius), "passes": bool(limit > radius),
            "min_radial_clearance_mm": float(limit-radius), "support_90_span_mm": length,
            "support_z_mm": interval, "best_circumferential_fraction": float(fractions.max())}


def gauge(mesh, port, datum):
    surface, center = local_shape(mesh, port, datum)
    limit = projected_radius(surface)
    search = datum["diameter_mm"]/2+6
    if not (0 < limit < search-.25) or mesh.contains([center])[0]:
        raise ValueError("Blocked centerline or insufficient radial search range")
    z, d = radial_scan(surface, search)
    if np.min(d) + .0001 < limit:
        raise ValueError("Profile ray below projected minimum")
    return {"limiting_diameter_mm": 2*limit, "center_mm": center.tolist(), "axis": port["axis"],
            "fixed": support(z, d, datum["diameter_mm"]/2-.1, limit),
            "adapted": support(z, d, limit-.1, limit)}


def calibration():
    """Regular 180-gon bores give closed-form radial limits at an edge midpoint."""
    datum = {"axis": [0., 0., 1.], "center_mm": [0., 0., 0.], "diameter_mm": 8.}
    cases = []
    for shift, depth in ((0., 6.), (.4, 6.), (0., 44.)):
        annulus = trimesh.creation.annulus(4., 8., height=depth, sections=180)
        record = gauge(annulus, dict(datum, center_mm=[shift, 0., 0.]), datum)
        expected = (8-2*shift)*np.cos(np.pi/180)
        expected_span = 0. if shift else min(depth, 2*HALF_LENGTH)
        span = record["fixed"]["support_90_span_mm"]
        if (abs(record["limiting_diameter_mm"] - expected) > 1e-7
                or record["fixed"]["passes"] != (expected > 7.8)
                or abs(span - expected_span) > 2*STEP_MM):
            raise ValueError("Probe self-check failed")
        cases.append({"offset_mm": shift, "depth_mm": depth, "expected_limit_mm": expected,
                      "measured_limit_mm": record["limiting_diameter_mm"], "support_mm": span})
    return cases


def witness(folder, data, gauges):
    """Intersect exact STEP solids with a clear/oversize pair on the old line."""
    import cadquery as cq

    path = folder/"assembly.step"
    sha = digest(path)
    if sha != data["sha256"]["assembly.step"]:
        raise ValueError(f"STEP checksum mismatch for {path}")
    model = cq.importers.importStep(str(path)).val()
    if not model.isValid() or len(model.Solids()) != 1:
        raise ValueError("Invalid STEP body")
    evidence = {}
    for name, spec in gauges.items():
        center, axis = np.array(spec["center_mm"]), np.array(spec["axis"])
        evidence[name] = {}
        for key, delta in (("fixed", 0.), ("oversize", .4)):
            diameter = spec["fixed"]["probe_diameter_mm"] + delta
            probe = cq.Solid.makeCylinder(diameter/2, 2*HALF_LENGTH,
                                         tuple(center-HALF_LENGTH*axis), tuple(axis))
            common = model.intersect(probe)
            if not common.isValid():
                raise ValueError("Invalid interference result")
            volume = float(sum(s.Volume(1e-6) for s in common.Solids()))
            evidence[name][key] = {
                "diameter_mm": diameter, "overlap_mm3": volume, "solid_count": len(common.Solids()),
                "consistent_with_stl": bool((volume > 1e-7) == (diameter > spec["limiting_diameter_mm"]))}
    return {"path": path.as_posix(), "sha256": sha, "ports": evidence}


def summary(report):
    labels = {"source": "原件", "old": "旧版", "new": "新版"}
    names = {"foot": "底孔", "crown": "顶面大孔", "offset": "偏心小孔"}
    lines = [
        "# 香薰机孔位独立复测",
        "",
        "所有长度均为毫米。沿用旧版坐标，不重新对齐。偏心小孔的两个测区固定在旧孔心，球半径分别为 8 和 12。",
        "",
        "## 几何偏差",
        "",
        "每行按原件到重建件、重建件到原件的顺序给出两项 P95，再列两方向中较大的采样极值。"
        "全件每向抽取 131072 个面积加权 Sobol 样本。局部先在相交三角形中取样再按球裁剪。"
        "外向子集仅取面法线与腔心至样点方向余弦大于 0.35 的点。全表其余统计包含内壁和孔壁。",
        "",
        "|版本|区域|原→件 P95|件→原 P95|较大极值|外向较大 P95|",
        "|---|---|---:|---:|---:|---:|",
    ]
    for key in report["distance"]["old"]["source_to_part"]:
        name, _, radius = key.partition("_r")
        area = "全件" if name == "whole" else f"{names[name]} R{radius}"
        for label, metrics in report["distance"].items():
            a, b = (metrics[k][key] for k in ("source_to_part", "part_to_source"))
            lines.append(f"|{labels[label]}|{area}|{a['all']['p95_mm']:.4f}|{b['all']['p95_mm']:.4f}|"
                         f"{max(a['all']['max_mm'], b['all']['max_mm']):.4f}|"
                         f"{max(a['outward']['p95_mm'], b['outward']['p95_mm']):.4f}|")
    lines += [
        "", "## 直杆通行与周向接近长度", "",
        "按旧版标称孔径减 0.20 选取假设直杆。对轴向 ±16 范围内的 STL 三角面做裁剪和正投影，"
        "最窄单边间隙小于零表示干涉。以 0.1 的轴向步长、2° 的角步长扫描孔壁，"
        "统计至少 90% 方位的单边间隙落在 0 至 0.20 内时，连续满足条件的最长深度。"
        "若直杆干涉，局部接近长度不能作为可用配合长度。",
        "",
        "|基准轴|对象|孔位|杆径|可过直径上限|最窄单边间隙|接近长度|",
        "|---|---|---|---:|---:|---:|---:|",
    ]
    for ref, items in report["gauges"].items():
        if ref == "new_axis" and items == report["gauges"]["old_axis"]:
            lines += ["", "新旧基准轴测量结果一致，表中只列旧轴。"]
            continue
        axis = "旧" if ref == "old_axis" else "新"
        for name in NAMES:
            for tag, ports in items.items():
                g, rod = ports[name], ports[name]["fixed"]
                lines.append(f"|{axis}|{labels[tag]}|{names[name]}|{rod['probe_diameter_mm']:.2f}|"
                             f"{g['limiting_diameter_mm']:.4f}|{rod['min_radial_clearance_mm']:.4f}|"
                             f"{rod['support_90_span_mm']:.1f}|")
    lines += [
        "", "## STEP 实体交叉验证", "",
        "沿旧轴将同一根直杆及增径 0.40 的对照杆分别与 STEP 回读件求交。表内为干涉体积，单位为立方毫米。",
        "",
        "|对象|孔位|直杆|加粗对照杆|",
        "|---|---|---:|---:|",
    ]
    for tag, check in report["step_old_axis"].items():
        for name, values in check["ports"].items():
            lines.append(f"|{labels[tag]}|{names[name]}|{values['fixed']['overlap_mm3']:.6f}|"
                         f"{values['oversize']['overlap_mm3']:.6f}|")
    lines += [
        "", "STL 与 STEP 通止结果" + ("一致。" if report["stl_and_step_agree"] else "存在差异，需复核。"),
        "", "## 适用边界", "",
        "测量对象为数字几何。孔轴和直杆规格沿用设计假设，原始造型无法证明实际配合尺寸。"
        "采样极值无法保证连续曲面处处达标。通行检查只覆盖指定轴上的局部圆柱体积。"
        "周向接近长度不代表承载能力、密封效果或真实接触长度。"
        "加工变形、装入路径和实物配合仍需单独验证。", "",
    ]
    return "\n".join(lines)


def axes(datum, proposed):
    a = frame(datum)[:, 2]
    b = frame(proposed)[:, 2]
    shift = np.array(proposed["center_mm"]) - datum["center_mm"]
    return {"axis_angle_deg": float(np.rad2deg(np.arccos(np.clip(abs(a@b), 0, 1)))),
            "datum_center_to_line_mm": float(np.linalg.norm(np.cross(shift, b))),
            "nominal_diameter_change_mm": proposed["diameter_mm"] - datum["diameter_mm"]}


def compare(old, new):
    delta = {}
    for region in old["source_to_part"]:
        delta[region] = {}
        for population in ("all", "outward"):
            def worst(section, metric):
                return max(section[k][region][population][metric] for k in ("source_to_part", "part_to_source"))
            delta[region][population] = {
                metric: {"old": worst(old, metric), "new": worst(new, metric),
                         "change": worst(new, metric) - worst(old, metric)}
                for metric in ("p95_mm", "p99_mm", "max_mm")}
    return delta


def run(out, candidate=None):
    source, raw_id, baseline = load_model(BASE, raw=True)
    old, old_id, _ = load_model(BASE)
    ports = dict(zip(NAMES, baseline["ports"], strict=True))
    models = {"source": source, "old": old}
    report = {
        "script_sha256": digest(Path(__file__)), "probe_self_check": calibration(),
        "files": {"source": raw_id, "old": old_id}, "datum": ports,
        "method": {
            "sampling": "Independent scrambled Sobol triangle-area samples, 2^17 whole, 2^16 before clipping each patch.",
            "seed": SEED, "region_radius_mm": REGIONS,
            "distance": "Unsigned nearest whole target triangle from sampled points inside old-center spheres, no ICP.",
            "outward": "Face normal cosine >0.35 from (0,0,80). Diagnostic subset only; all includes bores and inner wall.",
            "gauge": "Minimum radial STL surface distance after clipping triangles to +/-16 mm and projecting onto the normal plane.",
            "fixed": "Hypothetical rod at old CAD diameter minus 0.20 mm. No fabrication or mating tolerance asserted.",
            "adapted": "Probe diameter 0.20 mm below each individual limiting diameter; these rods are not interchangeable.",
            "support": "Longest consecutive depth span with >=90% rays within 0 to 0.20 mm radial gap; first hit, 2 deg, 0.1 mm steps.",
            "scope": "Geometric screen only. Passing is positive local radial clearance. Support is proximity, not contact or load capacity. Sampled distance extrema are not continuous bounds.",
        },
        "distance": {}, "gauges": {}, "ready_for_production": False,
    }
    frames = {"old_axis": ports}
    if candidate:
        fresh, fresh_id, audit = load_model(candidate)
        models["new"] = fresh
        report["files"]["new"] = fresh_id
        centers = np.array([p["center_mm"] for p in ports.values()])
        locations = np.array([p["center_mm"] for p in audit["ports"]])
        if centers.shape != locations.shape:
            raise ValueError("Port count changed")
        _, order = linear_sum_assignment(np.linalg.norm(centers[:, None]-locations[None, :], axis=2))
        frames["new_axis"] = {k: audit["ports"][j] for k, j in zip(ports, order)}
        report["axis_changes"] = {k: axes(ports[k], p) for k, p in frames["new_axis"].items()}
    for name, mesh in models.items():
        if name != "source":
            report["distance"][name] = {
                "source_to_part": distances(source, mesh, ports),
                "part_to_source": distances(mesh, source, ports)}
        for ref, mapping in frames.items():
            report["gauges"].setdefault(ref, {})[name] = {
                key: (report["gauges"]["old_axis"][name][key] if ref == "new_axis" and p == ports[key]
                      else gauge(mesh, p, ports[key])) for key, p in mapping.items()}
    report["step_old_axis"] = {"old": witness(BASE, baseline, report["gauges"]["old_axis"]["old"])}
    if candidate:
        report["step_old_axis"]["new"] = witness(candidate, audit, report["gauges"]["old_axis"]["new"])
        report["worst_direction"] = compare(report["distance"]["old"], report["distance"]["new"])
    checks = [c["consistent_with_stl"] for variant in report["step_old_axis"].values()
              for pair in variant["ports"].values() for c in pair.values()]
    report["stl_and_step_agree"] = all(checks)
    out.mkdir(parents=True, exist_ok=True)
    (out/"audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    (out/"report.md").write_text(summary(report), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--candidate", type=Path)
    args = parser.parse_args()
    result = run(args.out, args.candidate)
    print(json.dumps({k: s["offset"] for k, s in result["gauges"]["old_axis"].items()}, indent=2))
