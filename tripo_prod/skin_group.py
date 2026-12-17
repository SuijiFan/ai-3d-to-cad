"""Fair disjoint panels of one projection while preserving features between them."""
import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np

from .panel_step import _verify_panel, spline_face
from .patch_tool import _topology
from .skin_tool import _export_product, _fit_panel, _review_panel, _run, frame_of


def _build(source, mesh, spec, work):
    topology = _topology(mesh)
    if not topology["closed_volume"]:
        raise ValueError("input_not_closed")
    budget = spec["max_move_mm"]
    regions = []
    for item in spec["panels"]:
        center, frame = frame_of(dict(spec, center_mm=item["center_mm"]))
        size = np.array([item["width_mm"], item["height_mm"]], dtype=float)
        # Even panels at different depths must not overlap along the viewing axis.
        for c, extent in regions:
            if np.all(abs((center-c) @ frame[:,:2]) < (size+extent)/2):
                raise ValueError("overlapping_panels")
        regions.append((center, size))
    if not regions:
        raise ValueError("empty_group")

    delta = np.zeros(mesh.vertices.shape)
    editable = np.zeros(len(delta), bool)
    fits = []
    for center, size in regions:
        shift, active, surface, stats = _fit_panel(mesh, center, frame, size, budget)
        if np.any(active & editable):
            raise ValueError("shared_editable_vertices")
        editable |= active
        delta += shift
        fits.append((center, size, surface, stats))

    other, rotation = _export_product(source, mesh, frame, delta, editable, work, topology)
    panels = []
    for i, (center, size, (poles, ku, kv), stats) in enumerate(fits, 1):
        review, fields = _review_panel(mesh, other, rotation, center, frame, size, budget)
        name = f"panel_{i:02d}"
        path = work/f"{name}.step"
        poles = poles @ rotation.T
        try:
            cq.exporters.export(cq.Face(spline_face(poles, ku, kv)), str(path))
            cad = _verify_panel(path, poles, ku, kv)
        except Exception as exc:
            raise ValueError(f"{name} export failed: {exc}") from exc
        np.savez_compressed(work/f"{name}.npz", **fields)
        panels.append(dict(file=path.name, **stats, review=review, panel=cad))
    return dict(topology=topology, rotation_to_output=rotation.tolist(), panels=panels,
                protected_vertices_checked=int((~editable).sum()),
                protected_triangles_checked=int((~editable[mesh.faces].any(axis=1)).sum()),
                max_move_mm=float(np.linalg.norm(delta, axis=1).max()))


def run(source, plan, out):
    return _run(source, plan, out, _build)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("plan", type=Path)
    parser.add_argument("out", type=Path)
    result = run(**vars(parser.parse_args()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
