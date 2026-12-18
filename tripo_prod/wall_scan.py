"""Screen a checked binary STL for short inward chords without decimating it."""
import argparse
import json
from pathlib import Path

import numpy as np
from vtkmodules.util.numpy_support import numpy_to_vtk
from vtkmodules.vtkCommonCore import reference, vtkPoints
from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkGenericCell, vtkPolyData, vtkStaticCellLocator

from .contact_repair import _normals
from .patch_tool import digest


def _index(tri):
    # Keep STL face numbers, including on meshes with shared vertex coordinates.
    xyz = np.ascontiguousarray(tri.reshape(-1, 3))
    points = vtkPoints()
    points.SetData(numpy_to_vtk(xyz, deep=True))
    cells = vtkCellArray()
    cells.SetData(3, numpy_to_vtk(np.arange(len(xyz), dtype=np.int32), deep=True))
    surface = vtkPolyData()
    surface.SetPoints(points)
    surface.SetPolys(cells)
    tree = vtkStaticCellLocator()
    tree.SetDataSet(surface)
    tree.BuildLocator()
    return tree


def run(folder, out, *, min_wall_mm, dense_box_mm=None):
    if not np.isfinite(min_wall_mm) or min_wall_mm <= 0:
        raise ValueError("invalid_wall_minimum")
    path = folder/"product.stl"
    audit = json.loads((folder/"audit.json").read_bytes())
    sha = digest(path)
    if (audit.get("passed") is not True or audit.get("sha256", {}).get("product.stl") != sha
            or not audit.get("topology", {}).get("closed_volume")):
        raise ValueError("unverified_wall_input")
    with path.open("rb") as source:
        source.seek(80)
        count = int.from_bytes(source.read(4), "little")
    if not count or count != audit["topology"]["faces"] or path.stat().st_size != 84+50*count:
        raise ValueError("invalid_binary_stl")
    dtype = [("n", "<3f4"), ("xyz", "<f4", (3, 3)), ("attr", "<u2")]
    tri = np.memmap(path, dtype=dtype, offset=84, mode="r")["xyz"]
    box = None
    dense = set()
    if dense_box_mm is not None:
        box = np.asarray(dense_box_mm, dtype=float)
        if box.shape != (6,) or not np.isfinite(box).all() or (box[:3] >= box[3:]).any():
            raise ValueError("invalid_wall_box")
    area = np.empty(count)
    for start in range(0, count, 65536):
        block = tri[start:start+65536].astype(float)
        area[start:start+65536] = _normals(block)[1]
        if box is not None:
            near = ((block.min(1) <= box[3:]) & (block.max(1) >= box[:3])).all(axis=1)
            dense.update((start+np.flatnonzero(near)).tolist())
    if box is not None and not dense:
        raise ValueError("empty_wall_box")

    rng = np.random.default_rng(20261218)
    sampled = rng.choice(count, size=30000, p=area/area.sum())
    weights = rng.dirichlet(np.ones(3), size=len(sampled))
    edited = set(audit.get("wall", {}).get("affected_faces", []))
    for edit in audit.get("contacts", {}).get("edits", []):
        edited.update(edit["affected_faces"])
        edited.update(edit.get("flip", {}).get("faces", []))
    for change in audit.get("topology_repair", {}).get("retriangulated", []):
        edited.update(change["faces"])
    local = np.array([[1/3]*3, [.65, .175, .175], [.175, .65, .175], [.175, .175, .65],
                      [.1, .45, .45], [.45, .1, .45], [.45, .45, .1]])
    selected = edited | dense
    faces = np.r_[sampled, np.repeat(np.array(sorted(selected), int), len(local))]
    weights = np.vstack([weights, np.tile(local, (len(selected), 1))])
    xyz = np.einsum("ij,ijk->ik", weights, tri[faces].astype(float))
    normals = _normals(tri[faces].astype(float))[0]

    tree = _index(tri)
    length = tree.GetDataSet().GetLength()*1.01
    t, sub, cell_id = reference(0.), reference(0), reference(0)
    hit, uvw, cell = [0.]*3, [0.]*3, vtkGenericCell()
    invalid, grazing, risks, dense_risks = 0, 0, [], 0
    for i, (p, n) in enumerate(zip(xyz, normals)):
        ok = tree.IntersectWithLine(p-1e-6*n, p-length*n, 1e-10, t, hit, uvw, sub, cell_id, cell)
        if not ok or int(cell_id) == faces[i] or int(cell_id) < 0:
            invalid += 1
            continue
        other = int(cell_id)
        chord = float(np.linalg.norm(p-hit))
        cosine = float(n @ _normals(tri[[other]].astype(float))[0][0])
        if chord <= 1e-6 or cosine >= 0 or not np.isfinite(chord):
            invalid += 1
        elif chord < min_wall_mm:
            if cosine > -.8 or (tri[faces[i], :, None] == tri[other, None]).all(axis=2).any():
                grazing += 1
            else:
                dense_risks += int(i >= len(sampled) and int(faces[i]) in dense)
                risks.append(dict(face=int(faces[i]), center_mm=p.tolist(), back_face=other,
                                  chord_mm=chord, opposing_cosine=cosine,
                                  edited_probe=i >= len(sampled) and int(faces[i]) in edited))
    if digest(path) != sha:
        raise ValueError("changed_wall_source")
    risks.sort(key=lambda row: row["chord_mm"])
    report = dict(source_sha256=sha, min_wall_mm=min_wall_mm, faces=count, area_samples=len(sampled),
                  edited_faces=len(edited), edited_samples=len(edited)*len(local),
                  dense_box_mm=None if box is None else box.tolist(), dense_faces=len(dense),
                  dense_short_opposed=dense_risks, total_samples=len(faces),
                  invalid_samples=invalid, short_edge_or_grazing=grazing, short_opposed=len(risks),
                  witnesses=risks[:100], ready_for_production=False)
    out.mkdir(parents=True, exist_ok=False)
    (out/"wall.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--min-wall-mm", type=float, required=True)
    parser.add_argument("--dense-box-mm", type=float, nargs=6, help="probe every face in an STL XYZ box")
    result = run(**vars(parser.parse_args()))
    print(json.dumps({k: v for k, v in result.items() if k != "witnesses"}))
    raise SystemExit(1 if result["invalid_samples"] or result["short_opposed"] else 0)
