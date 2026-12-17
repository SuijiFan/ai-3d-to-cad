"""Offline one-object-per-plate validation of an accepted FDM design. Never sends a job."""

import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
from zipfile import ZipFile

from .design_plan import DesignPlan
from .design_studio import _fresh, _write
from .print_optimizer import slice_with_bambu_studio
from .print_profiles import get_material_profile, get_printer_profile


def verify_plate(target, name, printer, material):
    with ZipFile(target) as archive:
        if archive.testzip() is not None:
            raise ValueError("Damaged slice archive")
        config = json.loads(archive.read("Metadata/project_settings.config"))
        plates = ET.fromstring(archive.read("Metadata/slice_info.config")).findall("plate")
        if len(plates) != 1 or archive.getinfo("Metadata/plate_1.gcode").file_size <= 0:
            raise ValueError("Expected a single populated plate")
    metadata = {m.get("key"): m.get("value") for m in plates[0].findall("metadata")}
    objects = plates[0].findall("object")
    if (len(objects) != 1 or objects[0].get("skipped") != "false" or objects[0].get("name") != name
            or metadata.get("outside") != "false" or float(metadata.get("weight", 0)) <= 0):
        raise ValueError(f"Missing, skipped or outside object: {name}")
    if (config["printer_settings_id"] != Path(printer.bambu_machine_json).stem
            or material.name not in config["filament_type"]):
        raise ValueError("Printer or filament profile mismatch")
    warnings = [w.attrib for w in plates[0].findall("warning")]
    if any(w.get("msg") != "not_support_traditional_timelapse" for w in warnings):
        raise ValueError(f"Unreviewed slice warnings: {warnings}")
    return dict(object_name=name, warnings=warnings, outside=False, skipped=False,
                machine=config["printer_settings_id"], filament=config["filament_type"],
                plate_weight_g=float(metadata["weight"]), plate_seconds=int(metadata.get("prediction", 0)),
                plate_settings={k: config.get(k) for k in ("layer_height", "wall_loops", "sparse_infill_density")})


def slice_design(folder: Path, out: Path):
    raw = (folder / "design_plan.json").read_bytes()
    if "hardware" in json.loads(raw):
        from .drives import read_revision
        plan, audit = read_revision(folder)
    else:
        plan = DesignPlan.model_validate_json(raw)
        audit = json.loads((folder / "audit.json").read_bytes())
        if (not audit["passed"] or plan.process != "fdm" or audit["mesh_sha256"] != plan.mesh_sha256
                or audit.get("plan_sha256") != hashlib.sha256(raw).hexdigest()):
            raise ValueError("Use an accepted, unmodified FDM revision")
    printer = get_printer_profile(plan.printer)
    # Ordinary supports worked on the recessed faces where tree slicing failed.
    material = replace(get_material_profile(plan.material), default_support_type="normal(auto)")
    files = {p.stem: p for p in (folder / "print").glob("*.stl")}
    if not files or set(files) != set(audit["print_orientations"]):
        raise ValueError("Printed part list differs from the orientation audit")
    _fresh(out)
    with TemporaryDirectory(dir=out) as temp:
        for name, source in files.items():
            stats = audit["print_orientations"][name]
            digest = hashlib.sha256(source.read_bytes()).hexdigest()
            if digest != audit["sha256"]["print/" + source.name]:
                raise ValueError(f"Changed STL: {source.name}")
            target = Path(temp) / f"{name}.gcode.3mf"
            x, y, _ = stats["extents_mm"]
            result = slice_with_bambu_studio(
                [source], target, printer, material, overhang_pct=stats["after_overhang_pct"],
                bed_contact_ratio=stats["bed_contact_area_mm2"] / (x * y))
            if not result["slice_ok"] or result["layer_count"] < 1:
                raise ValueError(f"Slice failed: {name} {result.get('returncode')} {result.get('reason', '')}")
            result.update(verify_plate(target, source.name, printer, material), gcode_3mf=target.name,
                          input_sha256=digest, sha256=hashlib.sha256(target.read_bytes()).hexdigest())
            _write(Path(temp) / f"{name}.json", result)
        for path in Path(temp).iterdir():
            path.rename(out / path.name)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("revision", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    slice_design(args.revision, args.output)
