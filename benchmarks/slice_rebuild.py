"""Orient, independently slice and verify each reconstructed solid. No printer connection."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from tempfile import TemporaryDirectory
import argparse
import hashlib
import json

import trimesh

from tripo_prod.design_slice import verify_plate
from tripo_prod.design_studio import _fdm
from tripo_prod.print_optimizer import slice_with_bambu_studio
from tripo_prod.print_profiles import get_material_profile, get_printer_profile


def checked_files(folder):
    report = json.loads((folder / "audit.json").read_bytes())
    paths = sorted((folder / "parts").glob("*.stl"))
    recorded = {name: digest for name, digest in report["sha256"].items() if name.startswith("parts/")}
    actual = {"parts/" + p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    if not report["passed"] or not paths or recorded != actual:
        raise ValueError("Rebuild failed review or STL set changed since review")
    return paths


def validate(folder):
    plan = SimpleNamespace(printer="bambu_x1c", material="PLA", print_sections=[], operations=[])
    printer = get_printer_profile(plan.printer)
    material = replace(get_material_profile(plan.material), default_support_type="normal(auto)")
    files = checked_files(folder)
    meshes = {path.stem: trimesh.load_mesh(path) for path in files}
    if not meshes or not all(m.is_volume and m.body_count == 1 for m in meshes.values()):
        raise ValueError("Expected one closed solid per part")
    audit = {"source_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
             "plates": {}}
    with TemporaryDirectory(dir=folder) as temp:
        work = Path(temp)
        _fdm(meshes, plan, work / "print", audit)
        for name, stats in audit["print_orientations"].items():
            path = work / "print" / (name + ".stl")
            target = work / (name + ".gcode.3mf")
            x, y, _ = stats["extents_mm"]
            result = slice_with_bambu_studio(
                [path], target, printer, material, overhang_pct=stats["after_overhang_pct"],
                bed_contact_ratio=stats["bed_contact_area_mm2"] / (x * y))
            if not result["slice_ok"] or result["layer_count"] < 1:
                raise ValueError(f"{name} failed offline slicing: {result}")
            row = verify_plate(target, path.name, printer, material)
            row.update(layers=result["layer_count"], print_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
            audit["plates"][name] = row
            print(name, row["layers"], row["plate_weight_g"])
        (work / "print" / "slicing.json").write_text(json.dumps(audit, indent=2), encoding="utf8")
        (work / "print").rename(folder / "print")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    validate(parser.parse_args().folder)
