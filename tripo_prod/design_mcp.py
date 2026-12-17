"""Local-only design review tools. Run with python -m tripo_prod.design_mcp ROOT."""

import argparse
from functools import wraps
import json
from pathlib import Path, PureWindowsPath
import struct
from typing import Literal

from mcp.server.mcpserver import Image, MCPServer
from mcp.server.mcpserver.exceptions import ToolError

from .design_selection import SelectionBrief
from .design_repair import RepairPolicy
from .drives import PROPULSION, SERVOS, QuadDuty, ServoDuty


def _checked(fn):
    """Report expected validation errors as actionable tool errors, not server crashes."""
    @wraps(fn)
    def run(*args, **kwargs):
        try:
            return fn(*args, **kwargs)
        except FileExistsError as exc:
            raise ToolError("Use a new output folder") from exc
        except OSError as exc:
            raise ToolError(exc.strerror or "Workspace file error") from exc
        except (ValueError, struct.error) as exc:
            raise ToolError(str(exc)) from exc
    return run


def _inside(root: Path, value: str) -> Path:
    """Reject drive-relative names, NTFS streams, traversal and filesystem redirects."""
    rel = PureWindowsPath(value)
    if rel.anchor or not rel.parts:
        raise ValueError("Expected a path relative to the workspace")
    path = root
    for name in rel.parts:
        if ":" in name or name.endswith((".", " ")) or "\0" in name:
            raise ValueError("Invalid workspace path component")
        path /= name
        if path.is_symlink() or (hasattr(path, "is_junction") and path.is_junction()):
            raise ValueError("Linked paths are not permitted")
    if not path.resolve().is_relative_to(root):
        raise ValueError("Path outside the workspace")
    return path


def _check_glb(path: Path) -> None:
    """Check the GLB document before a mesh loader can resolve any external URI."""
    def check_object(obj):
        if "uri" in obj and not str(obj["uri"]).startswith("data:"):
            raise ValueError("External GLB references are not permitted")
        return obj

    with path.open("rb") as stream:
        magic, version, size, length, kind = struct.unpack("<4sIII4s", stream.read(20))
        if (magic != b"glTF" or version != 2 or size != path.stat().st_size
                or kind != b"JSON" or length > size - 20):
            raise ValueError("Expected a self-contained GLB 2.0 file")
        json.loads(stream.read(length), object_hook=check_object)
        if stream.tell() < size:
            length, kind = struct.unpack("<I4s", stream.read(8))
            if kind != b"BIN\0" or stream.tell() + length != size:
                raise ValueError("Unexpected GLB payload")


def create_server(root: Path) -> MCPServer:
    root = Path(root).resolve(strict=True)
    if not root.is_dir():
        raise ValueError("ROOT must be an existing directory")
    server = MCPServer(
        "tripo-design",
        instructions="Use workspace-relative paths and a new output folder per operation. Coordinates are in mm.",
    )

    def new_output(value: str) -> Path:
        folder = _inside(root, value)
        folder.mkdir(exist_ok=False)
        return folder

    def inspection(value: str) -> Path:
        folder = _inside(root, value)
        for filename in ("model.npz", "inspection.json"):
            if not _inside(root, f"{value}/{filename}").is_file():
                raise ValueError("Use an existing inspection folder")
        return folder

    @server.tool()
    @_checked
    def inspect_model(source: str, out: str, front: list[float], right: list[float],
                      units: str = "mm", tolerance_mm: float = 0.03) -> dict:
        """Inspect one local STL or embedded GLB. Provide front and right directions in source coordinates."""
        path = _inside(root, source)
        if not path.is_file() or path.suffix.lower() not in (".stl", ".glb"):
            raise ValueError("Expected one .stl or .glb file")
        if path.suffix.lower() == ".glb":
            _check_glb(path)
        dest = new_output(out)
        from . import design_studio
        return design_studio.inspect_model(path, dest, front=front, right=right,
                                           units=units, tolerance_mm=tolerance_mm)

    @server.tool()
    def get_plan_schema() -> dict:
        """Return the JSON schema accepted by execute_plan."""
        from .design_plan import DesignPlan
        return DesignPlan.model_json_schema()

    @server.prompt()
    def explore_forms(use_case: str) -> str:
        """Ask the connected design assistant to produce comparable alternatives."""
        return (
            f"Design brief: {use_case}\n"
            "Fix common units, axes, payload, keepouts, equipment, acceptance limits and costs first. "
            "Propose at least three mechanically distinct layouts. For each, identify what moves, "
            "the likely failure and one trade-off. Use inspect_model, view_image and probe on each "
            "available solid. Read get_plan_schema and submit a separate execute_plan per candidate. "
            "Retain failures. On a rejected design, inspect its failed check and propose independent material "
            "edits to repair_plan. Preserve clearances, payloads, target poses and protected zones. Allow "
            "bonded sections only for parts where the brief permits joints. Check what remains unverified. "
            "Use the local offline slicer for accepted revisions. Compare the folders "
            "with compare_designs under one brief. Repeat with a changed use case and an infeasible one. "
            "For independent hinges or four carried rotor discs inspect get_drive_catalog and call review_drive "
            "for nominal and adverse duty. State the assumed masses, voltage, time and current limits. "
            "Explain rejections, sensitivity and which physical tests remain. Do not invent missing data."
        )

    @server.tool()
    @_checked
    def repair_plan(folder: str, plan: dict, policy: RepairPolicy, out: str) -> dict:
        """Replay a plan from an inspection. Try bounded add/cut groups on matching failures, or X seams
        on named parts too large for the bed. Each trial gets its own folder. Does not run a slicer."""
        from .design_repair import repair_plan as repair
        source = inspection(folder)
        return repair(source, plan, policy, new_output(out))

    @server.tool()
    def get_drive_catalog() -> dict:
        """Return sourced 5 V servo estimates and the 7.4 V static motor-prop test curve."""
        return dict(servos=SERVOS, propulsion=PROPULSION)

    @server.tool()
    @_checked
    def review_drive(folder: str, duty: ServoDuty | QuadDuty) -> dict:
        """Read a reviewed FDM revision. Use explicit extra point masses and cyclic rotor order. Screening only."""
        from .drives import review_drive as review
        path = _inside(root, folder)
        for entry in ("design_plan.json", "audit.json", "parts"):
            _inside(root, f"{folder}/{entry}")
        for file in (path/"parts").iterdir():
            _inside(root, f"{folder}/parts/{file.name}")
        return review(path, duty)

    @server.tool()
    @_checked
    def compare_designs(folders: dict[str, str], brief: SelectionBrief) -> dict:
        """Compare accepted FDM revisions with offline_slice/ evidence. Use workspace-relative folders."""
        from .design_selection import compare_designs as compare
        if not 2 <= len(folders) <= 24:
            raise ValueError("Supply two to 24 candidate folders")
        paths = {}
        for label, value in folders.items():
            path = _inside(root, value)
            for entry in ("design_plan.json", "audit.json", "parts", "print", "offline_slice"):
                child = _inside(root, f"{value}/{entry}")
                if child.is_dir():
                    for file in child.iterdir():
                        _inside(root, f"{value}/{entry}/{file.name}")
            paths[label] = path
        if len(set(paths.values())) != len(paths):
            raise ValueError("Duplicate revision folder")
        return compare(paths, brief)

    @server.tool()
    @_checked
    def probe(folder: str, xy_mm: list[list[float]]) -> list[dict]:
        """Probe the inspected mesh at a list of [x, y] points in millimetres."""
        source = inspection(folder)
        from . import design_studio
        return design_studio.probe(source, xy_mm)

    @server.tool()
    @_checked
    def render_section(folder: str, out: str, axis: Literal["x", "y", "z"] = "y",
                       offset_mm: float = 0.0) -> dict:
        """Cut a section through the inspected body. Call view_image on out with name section.png."""
        source = inspection(folder)
        dest = new_output(out)
        from .design_studio import load_model
        from . import model_views
        from .preprocess import from_manifold
        model_views.render_section({"body": from_manifold(load_model(source))}, dest / "section.png",
                                   axis=axis, offset_mm=offset_mm)
        return {"folder": out, "name": "section.png", "axis": axis, "offset_mm": offset_mm}

    @server.tool()
    @_checked
    def execute_plan(folder: str, plan: dict, out: str) -> dict:
        """Apply a declarative design plan to an inspection and return the audit. Use a fresh output folder."""
        source = inspection(folder)
        dest = new_output(out)
        from . import design_studio
        return design_studio.execute_plan(source, plan, dest)

    @server.tool()
    @_checked
    def view_image(folder: str, name: Literal["views.png", "section.png", "motion.png"] = "views.png") -> Image:
        """View an inspection, section, assembly or articulated motion sheet."""
        _inside(root, folder)
        path = _inside(root, f"{folder}/{name}")
        data = path.read_bytes()
        if not data.startswith(b"\x89PNG\r\n\x1a\n"):
            raise ValueError("Expected a PNG image")
        return Image(data=data, format="png")

    return server


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", metavar="ROOT", type=Path)
    create_server(parser.parse_args().root).run(transport="stdio")
