"""Insert section break lines into the damaged fan and its marked extension."""
import numpy as np
import trimesh
from manifold3d import triangulate
from shapely import get_coordinates
from shapely.geometry import Polygon, box

from .contact_scan import fan_clearance, intersections, wall_rays
from .patch_tool import _topology
from .section_guide import design_height, review_section, section_frame


def _boundary(faces):
    edges = np.vstack([faces[:, [i, (i+1) % 3]] for i in range(3)])
    _, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True, return_counts=True)
    boundary = edges[counts[inverse.ravel()] == 1]
    links = dict(boundary)
    loop = [boundary[0, 0]]
    for _ in boundary:
        if loop[-1] not in links:
            raise ValueError("invalid_section_boundary")
        loop.append(links.pop(loop[-1]))
    if loop[-1] != loop[0]:
        raise ValueError("invalid_section_boundary")
    return loop[:-1]


def _strip_faces(rim, x, length):
    n = len(x)
    points = np.column_stack([np.r_[x, x[::-1]], np.repeat([length/2, -length/2], n)])
    polygon = Polygon(rim)
    if not polygon.is_valid or not polygon.contains_properly(Polygon(points)):
        raise ValueError("section_outside_fan")
    # The annulus shares its inner edges with the two ends and both shoulders.
    transition = triangulate([rim, points])
    i = np.arange(n-1)
    j = 2*n-1-i
    core = np.vstack([np.column_stack([j, j-1, i+1]), np.column_stack([j, i+1, i])])
    return points, np.vstack([transition, core+len(rim)]), len(core)


def _error_bound(local, length, row, fit):
    # Include transition facets. Float32 rounding can put a thin sliver of
    # them inside a shoulder or end of the requested rectangle.
    a, b, c = fit["base_coefficients_mm"][3:]
    q = np.array([[a, b/np.sqrt(2)], [b/np.sqrt(2), c]])/fit["radius_mm"]**2
    curvature = np.linalg.norm(q, 2)
    knots = np.array(row["section_mm"])[:, 0]
    slabs = [box(lo, -length/2, hi, length/2) for lo, hi in zip(knots, knots[1:])]
    bound = 0.
    for tri in local:
        polygon = Polygon(tri[:, :2])
        normal = np.cross(tri[1]-tri[0], tri[2]-tri[0])
        for slab in slabs:
            xy = get_coordinates(polygon.intersection(slab))
            if not len(xy):
                continue
            height = tri[0, 2]-(xy-tri[0, :2]) @ normal[:2]/normal[2]
            residual = np.max(abs(height-design_height(xy, row, fit)))
            # On any triangle of this convex piece, the interpolation
            # remainder is <= ||Q|| * diameter² * sum(i<j, wi*wj).
            bound = max(bound, residual+curvature*np.sum(np.ptp(xy, axis=0)**2)/3)
    return float(bound)


def rebuild(mesh, audit, row, length, budget, boxes, work, rotation):
    edits = audit["edits"]
    fit = edits[0]["reconstruction"]
    frame = section_frame(row, fit)
    center = np.array(row["center_mm"])
    v, f = np.asarray(mesh.vertices).astype("f").astype(float), np.asarray(mesh.faces)
    fan = np.unique([j for e in edits for j in e["affected_faces"]])
    width = np.array(row["section_mm"])[:, 0]
    strip = box(width[0], -length/2, width[-1], length/2)
    # Leave one clearance margin for transition triangles, avoiding slivers
    # where a shoulder would otherwise run almost through a boundary vertex.
    collar = np.flatnonzero(np.isin(f, fit["support_vertices"]).all(axis=1))
    projected = (v[f[collar]]-center) @ frame[:2].T
    margin = max(edits[0]["requested_wall_mm"], edits[0]["requested_gap_mm"])
    extra = [i for i, p in zip(collar, projected) if strip.distance(Polygon(p)) <= margin]
    fan = np.union1d(fan, np.asarray(extra, int))
    if (mesh.face_normals[fan] @ frame[2]).min() <= 0:
        raise ValueError("unsafe_section_projection")
    rim = _boundary(f[fan])
    removed_vertices = np.setdiff1d(f[fan], rim)
    local = (v[rim]-center) @ frame.T
    xy, patch, core = _strip_faces(local[:, :2], width, length)
    added = center+np.column_stack([xy, design_height(xy, row, fit)]) @ frame
    added = added.astype("f").astype(float)
    swept = np.vstack([v[np.unique(f[fan])], added])
    # Two graphs over the same fixed rim cannot differ more in height
    # than the combined range of all their vertices.
    bound = float(np.ptp((swept-center) @ frame[2]))
    if bound > budget:
        raise ValueError("section_budget")
    for lo, hi in boxes:
        if (swept.max(0) >= lo).all() and (swept.min(0) <= hi).all():
            raise ValueError("protected_contact")
    keep = np.ones(len(f), bool)
    keep[fan] = False
    ids = np.r_[rim, len(v)+np.arange(len(xy))]
    faces = np.vstack([f[keep], ids[patch]])
    vertices = np.vstack([v, added]) @ rotation.T
    path = work/"product.stl"
    trimesh.Trimesh(vertices, faces, process=False).export(path)
    other = trimesh.load_mesh(path)
    topology = _topology(other)
    if (not topology["closed_volume"] or topology["bodies"] != mesh.body_count
            or topology["euler"] != mesh.euler_number or len(other.vertices) != len(vertices)-len(removed_vertices)
            or not np.array_equal(other.triangles, vertices[faces])):
        raise ValueError("invalid_section_export")
    changed = np.arange(keep.sum(), len(faces))
    if (other.face_normals[changed] @ rotation @ frame[2]).min() < .6:
        raise ValueError("unsafe_section_projection")
    if intersections(other.vertices, other.faces):
        raise ValueError("section_self_intersection")
    targets = np.cumsum(keep)[edits[0]["target_faces"]]-1
    # The new shoulders may project onto adjacent backing triangles that
    # were never pierced. Stay on the same near-planar sheet.
    for _ in range(2):
        near = np.flatnonzero(np.isin(other.faces, other.faces[targets]).any(axis=1))
        targets = near[other.face_normals[near] @ rotation @ frame[2] <= -.995]
    if not len(targets):
        raise ValueError("cluster_wall")
    wall = other.triangles[targets] @ rotation
    rays = wall_rays(added, wall, other.face_normals[targets] @ rotation, -frame[2],
                     edits[0]["requested_wall_mm"])
    # Internal strip facets form one graph. A short transverse edge is
    # not the distance to another wall. Check every face outside it.
    gap = fan_clearance(other, changed, targets, external_only=True)
    if gap < margin:
        raise ValueError("section_clearance")
    tri = other.triangles[changed] @ rotation
    cut = review_section(tri, row, fit)
    error = _error_bound((tri-center) @ frame.T, length, row, fit)
    if not cut["covered"] or max(cut["max_error_mm"], error)+fit["registration_effect_mm"] > .01:
        raise ValueError("section_tolerance")
    return dict(topology=topology, section_id=row["id"], length_mm=length, removed_faces=fan.tolist(),
                unchanged_faces=int(keep.sum()), inserted_faces=len(patch), strip_faces=core,
                inserted_vertices=len(xy), removed_vertices=removed_vertices.tolist(),
                movement_bound_mm=bound, min_gap_mm=gap, min_wall_ray_mm=float(rays.min()),
                strip_error_bound_mm=error, stl_section=cut, after_pairs=[])
