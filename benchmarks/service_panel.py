"""Rebuild a serviceable controller and audit the exported STEP assembly."""

import argparse
import csv
from pathlib import Path

import cadquery as cq
import trimesh

from benchmarks.check_joint import verify
from benchmarks.dial_drawing import draw_dials
from benchmarks.lug_drawing import draw_lug
from benchmarks.mount_drawing import draw_mounts
from benchmarks.rebuild_dac import _sha, exterior, fit_checks
from benchmarks.shop_panel import _inspection, _part, _process, _replay, _save, candidate
from tripo_prod.panel_rebuild import build_stages, deviation, export, fit, inspect_exports, read_console
from tripo_prod.pattern_fit import FIELDS, review_csv
from tripo_prod.service_joint import BORE, COUNTER, DEPTH, HEAD, SCREW, SHANK, SOURCE, add_joint, check_service, lug_stages
from tripo_prod.shop_review import read_part


def _tables(out, p, features, joints):
    with (out/"BOM.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        rows = csv.writer(stream)
        rows.writerow(["每套", "数量", "材料或零件候选", "工序提案", "代表图档"])
        rows.writerow(["upper", 1, "ABS 牌号待定", "注塑后加工三处旋钮孔台及四个侧孔", "finished/upper.step"])
        rows.writerow(["base", 1, "ABS 牌号待定", "注塑后加工四个底孔", "finished/base.step"])
        for name in p["controls"]:
            rows.writerow([name, 1, "6061-T6", "车削外形，另评盲 D 孔", f"finished/{name}.step"])
        rows.writerow(["lug_1…4", 4, "6061-T6", "加工台阶、斜面及两处 M3×0.5 通螺纹", "lug.dxf"])
        rows.writerow(["side_1…4 / bottom_1…4", 8, SCREW, "采购候选，核对料号及实物", SOURCE])
    _inspection(out, p, features)
    with (out/"inspection.csv").open("a", newline="", encoding="utf8") as stream:
        rows = csv.writer(stream)
        for name, site in joints.items():
            pos = site["panel"]+"/"+name
            for key, value in zip("XYZ", site["origin_mm"]):
                rows.writerow([pos, "孔轴与外表面交点 "+key, round(value, 6), "按装配坐标系复测", "待签认", ""])
            for key, value in [("通孔直径", 2*BORE), ("沉孔直径", 2*COUNTER), ("沉孔深度", DEPTH)]:
                rows.writerow([pos, key, value, "沿对应面法向复测", "待签认", ""])
            rows.writerow([site["lug"]+"/"+name, "M3×0.5 通螺纹", "", "螺纹量规及实配", "待签认", ""])
            rows.writerow([pos, "合成径向偏心", "", "测量孔轴与内螺纹轴偏移，按实测直径复算余隙", "待签认", ""])
        rows.writerow(["assembly", "四块底面相对壳口高度", 0., "壳口共面夹具定位，复核四处贴合", "待签认", ""])
    with (out/"axes.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        rows = csv.writer(stream)
        rows.writerow(["孔位", "X mm", "Y mm", "Z mm", "向内 i", "向内 j", "向内 k", "板厚 mm", "进入连接块 mm"])
        for key, s in joints.items():
            rows.writerow([key, *s["origin_mm"], *s["axis"], s["thickness_mm"], s["penetration_mm"]])


def _bottom_pattern(out, joints):
    """Keep nominal design data separate from the blank first-article sheet."""
    sites = [f"bottom_{i}" for i in range(1, 5)]
    nominal = out/"bottom_nominal.csv"
    with nominal.open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        for site in sites:
            x, y, _ = joints[site]["origin_mm"]
            writer.writerow([site, x, y, x, y, x, y, 2*BORE, 2*COUNTER, 2*SHANK, 2*HEAD, 0.])
    with (out/"bottom_inspection.csv").open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, FIELDS)
        writer.writeheader()
        writer.writerows(dict(site=name) for name in sites)
    return review_csv(nominal, sites, 0.)


def run(source, out, width):
    raw, matrix = read_console(source, width)
    digest = _sha(source)
    p = candidate(fit(raw.vertices))
    # Reuse only the drafted, continuous lap geometry. No adhesive in this assembly.
    parts, features, stages = build_stages(p, bonded_lap=True)
    hardware, joints = add_joint(p, parts, stages)
    out.mkdir(parents=True, exist_ok=False)
    _save(out/"parameters.json", p)
    draw_dials(p, out/"dials.dxf")
    draw_lug(p["side_draft"], out/"lug.dxf")
    draw_mounts(p, joints, out/"mounts.dxf")
    _tables(out, p, features, joints)

    # The existing rotary envelope check operates on the housing and dials.
    reference = out/"validation"
    export(parts, reference)
    meshes, housing = inspect_exports(reference, parts, p, features)
    reviews = _process(out, parts, stages, features)
    for key in ("base", "upper"):
        pull = reviews[key]["stock"]["result"]
        projection = pull["planar_projection"]
        if (pull["obstructed_lines"] or pull["skipped_lines"] or pull["low_draft_area_mm2"] > 1e-6
                or not projection or projection["excess_mm2"] > 1e-6):
            raise ValueError(f"{key} blank needs further tooling review")

    assembly = cq.Assembly(name="Controller_C")
    for name, item in {**parts, **hardware}.items():
        if name in hardware:
            _part(item, out/"finished"/f"{name}.step")
        assembly.add(item, name=name)
    assembly.export(str(out/"assembly.step"))
    checks = verify(out)
    nominal = _bottom_pattern(out, joints)
    if not nominal["fit_at_datum"]:
        raise ValueError("Bottom screw pattern fails at nominal registration")
    members = {name:read_part(out/"finished"/f"{name}.step") for name in (*parts, *hardware)}
    reviews["lug_1"] = dict(process="CNC", quantity=4, thread_model="major diameter only",
                            replay=_replay(out, "lug_1", lug_stages(p), members["lug_1"]))
    motion = check_service(p, members, joints, read_part(out/"stock"/"base.step"))
    print("Assembly", checks["solid_count"], checks["contacts"], motion["reserved_clearance_mm"], flush=True)
    for name in hardware:
        v, f = members[name].tessellate(.005, .06)
        meshes[name] = trimesh.Trimesh([pt.toTuple() for pt in v], f)
    metrics = deviation(raw, meshes, p)
    zones = []
    for name, site in joints.items():
        view = "-Z" if site["panel"] == "base" else ("+X" if site["origin_mm"][0] > 0 else "-X")
        zones.append(dict(name=name, center_mm=site["origin_mm"], normal=site["axis"],
                          views=[view], radius_mm=COUNTER, axial_mm=[-1, site["thickness_mm"]+1]))
    hashes = {str(path.relative_to(out).as_posix()):_sha(path) for path in out.rglob("*")
              if path.is_file() and "validation" not in path.relative_to(out).parts}
    local = exterior(raw, meshes, p, features, digest, hashes, out, counterbores=zones)
    report = dict(source=source.name, source_sha256=digest, source_to_mm=matrix.tolist(), features=features,
                  processes=reviews, housing_and_dials=housing, service=motion, joints=joints,
                  bottom_nominal=nominal,
                  fastener=SCREW, fastener_reference=SOURCE, nominal_threads_only=True,
                  geometry_checks=fit_checks(metrics), deviation=metrics, exterior_check=local["passed"],
                  ready_for_tooling=False, ready_for_production=False,
                  limits=["Candidate materials and tolerances. No threaded contact mechanics.",
                          "No electronics, encoder retention, mold simulation or hardware test."])
    _save(out/"audit.json", report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--width", type=float, required=True)
    args = parser.parse_args()
    result = run(args.source, args.out, args.width)
    print(result["geometry_checks"], result["exterior_check"])
    raise SystemExit(0 if result["exterior_check"] and all(result["geometry_checks"].values()) else 1)
