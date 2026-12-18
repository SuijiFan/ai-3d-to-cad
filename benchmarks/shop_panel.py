"""Build and check alternative factory review packages from one Tripo controller GLB."""

import argparse
import copy
import csv
import json
import math
from pathlib import Path

from benchmarks.dial_drawing import draw_dials
from benchmarks.rebuild_dac import _sha, exterior, fit_checks
from tripo_prod.panel_rebuild import build_stages, deviation, export, fit, inspect_exports, read_console
from tripo_prod.shop_review import compare_stage, radial_stack, read_part, review_file


def _save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False, ensure_ascii=False), encoding="utf8")


def _part(shape, path):
    shape.exportStep(str(path))
    result = read_part(path)
    if abs(result.Volume() - shape.Volume()) > 1e-5 or (result.Center()-shape.Center()).Length > 1e-6:
        raise ValueError(f"Individual part export failed for {path.name}")
    return result


def _replay(out, name, stage, final):
    blank, operations = stage
    stock = _part(blank, out/"stock"/f"{name}.step")
    paths = [out/"removal"/f"{name}_{i:02d}_{key}.step"
             for i, key in enumerate(operations, 1)]
    tools = [_part(tool, path) for tool, path in zip(operations.values(), paths)]
    result = compare_stage(stock, tools, final)
    result["order"] = [path.name for path in paths]
    return result


def _process(out, parts, stages, features):
    """Check the final parts and the intermediate solids at their respective operations."""
    for folder in ("finished", "stock", "removal"):
        (out/folder).mkdir()
    reviews = {}
    for name, item in parts.items():
        target_path = out/"finished"/f"{name}.step"
        final = _part(item, target_path)
        pose = features["controls"].get(name)
        setup = (dict(axis=pose["normal"], origin=pose["center_mm"])
                 if pose else dict(axis=(0, 0, 1), draft_deg=1.))
        row = reviews[name] = dict(finished=review_file(target_path, **setup))
        if name in stages:
            row["replay"] = _replay(out, name, stages[name], final)
            row["stock"] = review_file(out/"stock"/f"{name}.step", **setup)
    return reviews


def candidate(original):
    """Alternative permanent joint. Increase shallow tapers, retaining the seam datum at z=0."""
    p = copy.deepcopy(original)
    for key in ("side_draft", "rear_draft", "front_draft"):
        p[key] = max(p[key], math.tan(math.radians(1.1)))
    return p


def _sheets(out, p, bonded, features, reviews):
    with (out/"BOM.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        rows = csv.writer(stream)
        rows.writerow(["单台形体评审", "用量", "材料假设", "工序提案", "确认项", "成品体积 mm3", "成品图档"])
        for name, row in reviews.items():
            knob = name in p["controls"]
            if knob:
                process = "车削外形，盲 D 孔需另评加工方法"
                check = "编码器实轴、止退、表面处理与刀具空间"
            else:
                process = "注塑候选" + ("，成型后沿斜面法向加工三孔和沉台" if name == "upper" else "")
                check = "粘接、固化与返修风险" if bonded else "柱背及止口倒扣、螺钉选型"
            rows.writerow([name, 1, "6061-T6 候选" if knob else "ABS 候选，牌号待定",
                           process, check, round(row["finished"]["volume_mm3"], 4), f"finished/{name}.step"])
    _inspection(out, p, features)


def _inspection(out, p, features):
    cfg = p["construction"]
    with (out/"inspection.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        rows = csv.writer(stream)
        rows.writerow(["位置", "特征", "CAD 名义值 mm", "核查方法建议", "验收公差", "首件实测"])
        def add(part, feature, nominal, method):
            rows.writerow([part, feature, round(nominal, 5), method, "待签认", ""])
        for name, pose in features["controls"].items():
            knob = p["controls"][name]
            for axis, coord in zip("XYZ", pose["center_mm"]):
                add("upper/"+name, "轴线与面板交点 "+axis, coord, "按装配坐标系测量，基准转换待定")
            add("upper/"+name, "通孔直径", 2*(cfg["stem_radius_mm"]+cfg["stem_clearance_mm"]), "塞规与三坐标")
            add("upper/"+name, "沉台直径", 2*(knob["radius_mm"]+cfg["radial_margin_mm"]), "沿面板法向测量")
            add("upper/"+name, "沉台深度", cfg["recess_depth_mm"], "从面板平面沿法向测量")
            add(name, "外径", 2*knob["radius_mm"], "外径千分尺")
            add(name, "柄径", 2*cfg["stem_radius_mm"], "外径千分尺")
            add(name, "D 孔圆弧直径", 4, "轮廓量测与实轴试配")
            add(name, "D 孔跨平面", 3.6, "轮廓量测与实轴试配")
            add(name, "D 孔深度", cfg["wall_mm"]+4.5, "深度量规")
        add("base", "止口高度", cfg["lap_height_mm"], "底盖结合面起测")
        add("assembly", "止口单边名义水平间隙", cfg["lap_clearance_mm"], "配对截面测量直边")
        for i, _ in enumerate(features["bosses"], 1):
            add(f"upper/{i}", "螺柱底孔直径", 2.6, "塞规")
            add(f"base/{i}", "紧固通孔直径", 3.5, "塞规")


def run(source, out, width):
    raw, matrix = read_console(source, width)
    original = fit(raw.vertices)
    digest = _sha(source)
    out.mkdir(parents=True, exist_ok=False)
    draw_dials(original, out/"dials.dxf")
    for folder, bonded, params in [("A_screws", False, original), ("B_bonded", True, candidate(original))]:
        target = out/folder
        target.mkdir()
        parts, features, stages = build_stages(params, bonded_lap=bonded)
        _save(target/"parameters.json", params)
        export(parts, target)
        meshes, audit = inspect_exports(target, parts, params, features)
        reviews = _process(target, parts, stages, features)
        _sheets(target, params, bonded, features, reviews)
        metrics = deviation(raw, meshes, params)
        hashes = {k:_sha(target/k) for k in ["parameters.json", "assembly.step", *[f"parts/{n}.stl" for n in parts]]}
        local = exterior(raw, meshes, params, features, digest, hashes, target)
        cfg = params["construction"]
        stem = 2*cfg["stem_radius_mm"]
        bore = stem + 2*cfg["stem_clearance_mm"]
        audit.update(source=source.name, source_sha256=digest, source_to_mm=matrix.tolist(), bonded_lap=bonded,
                     features=features, processes=reviews, deviation=metrics, geometry_checks=fit_checks(metrics),
                     exterior_check=local["passed"], ready_for_tooling=False, ready_for_production=False,
                     radial_scenarios_only=[radial_stack(bore, stem, .10, .04, e, .03) for e in (.20, .31)],
                     limits=["Review geometry only. Missing electronics and encoder retention.",
                             "Material, quantities, tolerances, finish, joining and trial parts unconfirmed.",
                             "No mold flow, shrinkage, electrode or physical process qualification."])
        _save(target/"audit.json", audit)
        print(folder, metrics["all_surface"]["p95_mm"], local["passed"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--width", type=float, required=True, help="Reference width in mm")
    args = parser.parse_args()
    run(args.source, args.out, args.width)
