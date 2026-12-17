"""Known-location challenge on frozen, stage-1 Tripo meshes.

Run from the project root with python -m benchmarks.patch_holdout.
Only the corrupted input and requested region are supplied to repair_patch.
"""

import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh


OUT = Path("benchmark_out/fair/holdout")
LIMITS = dict(min_drop=.65, control_max_mm=.10)
# Fixed before running repair. Curved disks with >=30 vertices and smooth surrounds.
# Name, nominal radius in mm, center, approximate outward axis.
SITES = {
    "01": ("手电钻", 4., [-8.2922, -64.9853, 15.2994], [-.49244, -.8432, .21569]),
    "09": ("头戴耳机", 4., [-22.3557, .1135, 174.5609], [.28051, .07134, -.9572]),
    "15": ("电水壶", 8., [-33.1318, 35.0557, 76.8256], [-.77865, .60646, .16099]),
}
SECOND = {
    "02": ("悬臂台灯", 4., [21.5674, 18.5977, -106.9884], [.06341, -.09661, .9933]),
    "03": ("香薰机内壁", 4., [-37.9266, 11.3642, 10.9247], [.94896, -.29339, -.11573]),
    "08": ("猫咪不倒翁", 4., [.5288, 52.9608, 27.2453], [.00953, .95336, .30168]),
}
# Previously unused locations on the same fixtures, not unseen products.
# Skip one kettle candidate where a synthetic dent alone would flip a face.
THIRD = {
    "01": ("手电钻", 4., [9.5801, -78.585, -45.6543], [.55841, -.82746, .05907]),
    "09": ("头戴耳机", 4., [8.002, -.9346, 177.3649], [-.09495, -.01575, -.99536]),
    "15": ("电水壶", 8., [18.049, 55.8408, 82.0781], [.11528, .97891, .16867]),
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def errors(points, target):
    d = np.linalg.norm(points-target, axis=1)
    return dict(rms_mm=float(np.sqrt(np.mean(d*d))), peak_mm=float(d.max()))


def evaluate(reference, spec, repair):
    name, radius, center, axis = spec
    n = np.array(axis)/np.linalg.norm(axis)
    v = np.asarray(reference.vertices)
    z = (v-center) @ n
    r = np.linalg.norm(v-center-z[:, None]*n, axis=1)/radius
    core = (r < 1.) & (np.abs(z) < radius)
    if core.sum() < 30 or not reference.is_volume:
        raise ValueError("Unexpected fixture geometry")
    points = v[core]
    _, _, vt = np.linalg.svd(points-points.mean(axis=0), full_matrices=False)
    rows = []
    for label, ratio in [("凸起", .15), ("凹坑", -.17), ("原件", 0.)]:
        corrupted = v.copy()
        # C2 smooth displacement, compact support, zero outside 85% of the disk.
        height = ratio*radius*np.maximum(0., 1.-(r[core]/.85)**2)**3
        corrupted[core] += height[:, None]*n
        input_mesh = trimesh.Trimesh(corrupted.copy(), reference.faces.copy(), process=False)
        before = errors(corrupted[core], points)
        if not input_mesh.is_volume or np.any(np.sum(reference.face_normals*input_mesh.face_normals, axis=1) <= 0):
            raise ValueError("Injection would invalidate source")
        output, audit = repair(input_mesh.copy(), list(center), list(axis), radius)
        same = output.vertices.shape == v.shape and np.array_equal(output.faces, reference.faces)
        if not same:
            raise ValueError("Correspondence lost")
        after = errors(output.vertices[core], points)
        outside = float(np.linalg.norm(output.vertices[~core]-v[~core], axis=1).max())
        flips = int(np.sum(np.sum(input_mesh.face_normals*output.face_normals, axis=1) <= 0))
        passes = bool(outside == 0 and not flips and output.is_volume)
        drop = {k: 1.-after[k]/before[k] for k in before} if ratio else None
        quality = (audit["applied"] and min(drop.values()) >= LIMITS["min_drop"]
                   if ratio else after["peak_mm"] <= LIMITS["control_max_mm"])
        rows.append(dict(case=label, height_mm=ratio*radius, before=before, after=after, drop=drop,
                         outside_max_mm=outside, flips=flips, same_indices=same,
                         volume=bool(output.is_volume), passed=bool(passes and quality), audit=audit))
    return dict(name=name, radius_mm=radius, center_mm=center, outward_axis=axis,
                core_vertices=int(core.sum()), plane_residual_span_mm=float(np.ptp(points@vt[-1])),
                components=int(reference.body_count), euler=int(reference.euler_number), cases=rows)


def markdown(report):
    lines = ["# 已知修复位置的跨模型复测 · " + report["group"], "",
             "在三份 Tripo 原始 GLB 的第 1 阶段网格上，各选一块连续弯曲且周围完好的曲面。测试前按二次曲面残差、法向和点数筛选稳定区域。"
             "每次只交给算法待测网格、中心、朝向和半径。未注入时使用原件作为对照。各次以注入前同一顶点的位置为基准，单位为 mm。", "",
             "预设要求为误差均方根与最大值都下降至少 65%，对照最大变化不超过 0.10 mm。修复域外顶点须保持原位，索引不变、闭合且无翻面。", "",
             "|模型|情形|修复前 RMS|修复后 RMS|修复前峰值|修复后峰值|域外最大变化|结果|",
             "|---|---|---:|---:|---:|---:|---:|---|"]
    for item in report["products"].values():
        for row in item["cases"]:
            a, b = row["before"], row["after"]
            result = "通过" if row["passed"] else "未通过 " + row["audit"].get("reason", "")
            lines.append(f'|{item["name"]}|{row["case"]}|{a["rms_mm"]:.4f}|{b["rms_mm"]:.4f}|'
                         f'{a["peak_mm"]:.4f}|{b["peak_mm"]:.4f}|{row["outside_max_mm"]:.4f}|{result}|')
    lines.extend(["", "本试验只验证已标注区域内的人工损伤恢复。三份基准都已焊接与减面，可能含有生成误差。"
                  "未验证自动定位、自然损伤的真实形状、复杂接缝或实体生产。"])
    return "\n".join(lines)+"\n"


def run(sites, prefix, group):
    from tripo_prod import patch_repair

    products = {}
    for key, spec in sites.items():
        fixture = OUT/f"{key}.npz"
        prep = OUT/f"{key}_stage1.json"
        src = Path(json.loads(prep.read_bytes())["input_path"].replace("\\", "/"))
        with np.load(fixture) as data:
            mesh = trimesh.Trimesh(data["v"], data["f"], process=False)
        result = evaluate(mesh, spec, patch_repair.repair_patch)
        if sites is THIRD:
            result["previous_site_distance_mm"] = float(np.linalg.norm(np.subtract(spec[2], SITES[key][2])))
        result.update(glb=src.as_posix(), glb_sha256=digest(src), input_sha256=digest(fixture),
                      stage1_sha256=digest(prep))
        products[key] = result
    cases = [c for p in products.values() for c in p["cases"]]
    summary = dict(recovered=sum(c["passed"] and c["height_mm"] != 0 for c in cases),
                   controls_passed=sum(c["passed"] and c["height_mm"] == 0 for c in cases),
                   all_passed=all(c["passed"] for c in cases))
    report = dict(group=group, script_sha256=digest(Path(__file__)), repair_sha256=digest(Path(patch_repair.__file__)),
                  limits=LIMITS, products=products, summary=summary)
    (OUT/f"{prefix}.json").write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf8")
    (OUT/f"{prefix}.md").write_text(markdown(report), encoding="utf8")
    print(group, summary)
    return summary["all_passed"]


if __name__ == "__main__":
    regression = run(SITES, "report", "首组，已用于调整算法")
    second = run(SECOND, "report_b", "第二组，已用于调整算法")
    independent = run(THIRD, "independent", "第三组，既有产品的新位置，未用于调整算法")
    raise SystemExit(0 if regression and second and independent else 1)
