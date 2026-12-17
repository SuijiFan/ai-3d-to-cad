"""Cut a physical-scale ring sample from a reviewed, Z-up product STL."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh
from shapely.geometry import Polygon

from .patch_tool import digest
from .skin_tool import frame_of


def _rings(mesh, z):
    edges = mesh.edges[trimesh.grouping.group_rows(mesh.edges_sorted, require_count=1)]
    rim = edges[(mesh.vertices[edges, 2] == z).all(axis=1)]
    loops = trimesh.graph.traversals(rim, mode="dfs")
    return sorted([mesh.vertices[g, :2] for g in loops], key=lambda p: Polygon(p).area, reverse=True)


def _make(mesh, lo, hi):
    cut = mesh.slice_plane([[0, 0, lo], [0, 0, hi]], [[0, 0, 1], [0, 0, -1]])
    # Weld intersections before rounding to avoid one-ULP cracks. Triangulate
    # caps after rounding so very thin cap faces cannot invert on STL export.
    cut.merge_vertices()
    side = trimesh.Trimesh(cut.vertices.astype(np.float32), cut.faces)
    ends = [_rings(side, z) for z in (lo, hi)]
    parts = [side]
    radius = None
    if all(len(rings) == 1 for rings in ends):
        # Projection onto the centroid direction bounds the radial distance
        # from below everywhere on each triangle. Leave >=3 mm radial stock.
        xy = side.triangles[:, :, :2]
        radial = trimesh.util.unitize(xy.mean(axis=1))
        radius = float(np.floor(np.einsum("ijk,ik->ij", xy, radial).min()-3))
        if radius <= 0:
            raise ValueError("insufficient_bore_clearance")
        bore = trimesh.creation.cylinder(radius=radius, height=hi-lo, sections=144)
        bore.apply_translation([0, 0, (hi+lo)/2])
        bore.update_faces(bore.face_normals[:, 2] == 0)
        bore.remove_unreferenced_vertices()
        bore.invert()
        bore.vertices = bore.vertices.astype(np.float32)
        parts.append(bore)
        for rings, z in zip(ends, (lo, hi)):
            rings.extend(_rings(bore, z))
    areas = []
    for rings, z, sign in zip(ends, (lo, hi), (-1, 1)):
        if len(rings) != 2:
            raise ValueError("expected_two_rims_at_each_end")
        poly = Polygon(rings[0], rings[1:])
        if not poly.is_valid or poly.area <= 0:
            raise ValueError("invalid_annular_cap")
        pts, faces = trimesh.creation.triangulate_polygon(poly, engine="manifold")
        parts.append(trimesh.Trimesh(np.column_stack([pts, np.full(len(pts), z)]), faces[:, ::sign]))
        areas.append(float(poly.area))
    result = trimesh.util.concatenate(parts)
    result.merge_vertices()
    return result, radius, areas


def _keys(triangles):
    # Match oriented facets up to cyclic permutation of the three vertices.
    t = np.asarray(triangles, dtype=np.float32)
    start = np.lexsort(t.transpose(2, 0, 1))[:, 0]
    ordered = t[np.arange(len(t))[:, None], (np.arange(3)+start[:, None]) % 3]
    return np.ascontiguousarray(ordered).reshape(-1, 9).view("V36").ravel()


def _check(mesh, sample, lo, hi, areas):
    if (not sample.is_volume or sample.body_count != 1 or sample.euler_number != 0
            or not np.array_equal(sample.bounds[:, 2], [lo, hi])):
        raise ValueError("invalid_ring_topology_or_height")
    for z, sign, area in zip((lo, hi), (-1, 1), areas):
        cap = (sample.triangles[:, :, 2] == z).all(axis=1)
        if (np.any(sample.face_normals[cap, 2]*sign < .99999)
                or not np.isclose(sample.area_faces[cap].sum(), area, rtol=1e-7)):
            raise ValueError("invalid_cap_orientation_or_area")
    z = mesh.triangles[:, :, 2]
    original = mesh.triangles[((z > lo) & (z < hi)).all(axis=1)]
    if not len(original) or not np.isin(_keys(original), _keys(sample.triangles)).all():
        raise ValueError("unverified_original_facets")
    return len(original)


def run(folder):
    record = json.loads((folder/"audit.json").read_bytes())
    source = folder/"product.stl"
    if not record["passed"] or record["sha256"]["product.stl"] != digest(source):
        raise ValueError("unverified_product")
    plan = record["plan"]
    center, frame = frame_of(plan)
    rotation = np.array(record["rotation_to_output"])
    if (len(plan["bands_mm"]) != 1 or not np.allclose(rotation @ frame[:, 2], [0, 0, 1])
            or not np.allclose((rotation @ center)[:2], 0)):
        raise ValueError("expected_one_centered_z_band")
    lo, hi = (np.array(plan["bands_mm"][0]) + (rotation @ center)[2]).astype(np.float32).tolist()
    mesh = trimesh.load_mesh(source)
    if not mesh.is_volume or mesh.body_count != 1 or not mesh.bounds[0, 2] < lo < hi < mesh.bounds[1, 2]:
        raise ValueError("invalid_product_or_band")
    sample, radius, areas = _make(mesh, lo, hi)
    with TemporaryDirectory(dir=folder) as temp:
        work = Path(temp)/"proof"
        (work/"parts").mkdir(parents=True)
        path = work/"parts/sample.stl"
        sample.export(path)
        stl = trimesh.load_mesh(path)
        count = _check(mesh, stl, lo, hi, areas)
        audit = dict(passed=True, ready_for_production=False, product_sha256=record["sha256"]["product.stl"],
                     cut_z_mm=[lo, hi], added_bore_radius_mm=radius, cap_areas_mm2=areas,
                     preserved_complete_facets=count, faces=len(stl.faces), bodies=stl.body_count,
                     euler=int(stl.euler_number), volume_mm3=float(stl.volume),
                     sha256={"parts/sample.stl": digest(path)})
        (work/"audit.json").write_text(json.dumps(audit, indent=2, allow_nan=False), encoding="utf8")
        work.rename(folder/"proof")
    return audit


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(run(parser.parse_args().folder), indent=2))
