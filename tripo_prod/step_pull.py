"""Sample two-sided straight-pull access on one CAD solid in millimetres."""

import math

import numpy as np
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.ElCLib import ElCLib
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.IntCurveSurface import IntCurveSurface_In, IntCurveSurface_Out
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt


def _face_samples(face, axis, limit):
    # Give small bores and ledges their own samples regardless of projected area.
    vertices, indices = face.tessellate(.005, .1)
    if not indices:
        raise ValueError("A face could not be sampled")
    tri = np.array([v.toTuple() for v in vertices])[indices]
    weights = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)
    points = tri[weights > 0].mean(axis=1)
    weights = weights[weights > 0]
    if not len(points):
        raise ValueError("A face has no measurable triangles")
    if face.geomType() == "PLANE":
        cosine = np.full(len(points), abs(face.normalAt().dot(axis)))
    else:
        # Projecting every triangle centre onto a trimmed spline can dominate the
        # review. Distribute a bounded set of normal probes by area on large faces.
        if len(points) > 512:
            cumulative = np.cumsum(weights)
            ids = np.searchsorted(cumulative, (np.arange(512)+.5)*cumulative[-1]/512)
            points, weights = points[ids], np.ones(512)
        cosine = np.array([abs(face.normalAt(tuple(p)).dot(axis)) for p in points])
    # Do not split one analytic cone across the threshold on round-off alone.
    low_area = face.Area() * weights[cosine < limit - 1e-12].sum() / weights.sum()
    # Lines parallel to a local wall are not useful witnesses.
    points = points[cosine > 1e-8]
    return points[::max(1, math.ceil(len(points)/64))], float(low_area)


def _intervals(line, reach, hits, classifier):
    """Discard edge, grazing and inconsistent crossings instead of pairing them."""
    hits.Perform(line, -reach, reach)
    if not hits.IsDone() or not hits.NbPnt() or hits.NbPnt() % 2:
        return None
    crosses = []
    for i in range(1, hits.NbPnt()+1):
        expected = IntCurveSurface_In if i % 2 else IntCurveSurface_Out
        if hits.State(i) != TopAbs_IN or hits.Transition(i) != expected:
            return None
        distance = hits.WParameter(i)
        if crosses and distance - crosses[-1] <= 1e-5:
            return None
        crosses.append(distance)
    if len(crosses) > 2:
        # Verify alternating material and void on the B-Rep for every obstruction.
        for i, (a, b) in enumerate(zip(crosses, crosses[1:])):
            classifier.Perform(ElCLib.Value_s((a+b)/2, line), 1e-7)
            if classifier.State() != (TopAbs_OUT if i % 2 else TopAbs_IN):
                return None
    return [[a, b] for a, b in zip(crosses[::2], crosses[1::2])]


def _planar_projection(body, direction):
    """Each interval of solid contributes two projected boundary layers almost everywhere."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    if (any(f.geomType() != "PLANE" for f in body.Faces())
            or any(e.geomType() != "LINE" for e in body.Edges())):
        return None
    u = np.cross(direction, np.eye(3)[np.argmin(abs(direction))])
    u /= np.linalg.norm(u)
    points, triangles = body.tessellate(.005, .1)
    uv = np.array([v.toTuple() for v in points]) @ np.column_stack((u, np.cross(direction, u)))
    projections = [Polygon(tri) for tri in uv[triangles]]
    footprint = unary_union([p for p in projections if p.area > 0]).area
    total = math.fsum(p.area for p in projections) / 2
    if not 0 < footprint <= total + 1e-6:
        raise ValueError("Projected area consistency check failed")
    return dict(footprint_mm2=footprint, excess_mm2=max(0., total - footprint),
                method="All planar triangles. Each additional material interval counts once per projected area.")


def pull_review(solid, axis, min_draft_deg):
    """Report witnesses, not a certificate. Intervals use origin_mm + t * axis."""
    import cadquery as cq

    direction = np.asarray(tuple(axis), dtype=float)
    length = np.linalg.norm(direction)
    if direction.shape != (3,) or not math.isfinite(length) or length <= 0:
        raise ValueError("Expected a finite non-zero draw direction")
    if not 0 <= min_draft_deg < 90:
        raise ValueError("Expected a draft threshold in [0, 90) degrees")
    bodies = solid.Solids()
    if len(bodies) != 1 or not bodies[0].isValid() or bodies[0].Volume() <= 0:
        raise ValueError("Expected one valid, positive CAD solid")
    body = bodies[0].copy()
    direction /= length
    vector = cq.Vector(*direction)
    draw = gp_Dir(*direction)
    limit = math.sin(math.radians(min_draft_deg))
    hits = IntCurvesFace_ShapeIntersector()
    hits.Load(body.wrapped, 1e-7)
    classifier = BRepClass3d_SolidClassifier(body.wrapped)
    reach = body.BoundingBox().DiagonalLength + 1
    seen = set()
    examples = []
    tested = skipped = obstructed = 0
    low_area = 0.
    for face in body.Faces():
        points, area = _face_samples(face, vector, limit)
        low_area += area
        recorded = False
        for point in points:
            projection = tuple(np.round(point - direction * (direction @ point), 7))
            if projection in seen:
                continue
            seen.add(projection)
            intervals = _intervals(gp_Lin(gp_Pnt(*point), draw), reach, hits, classifier)
            if intervals is None:
                skipped += 1
                continue
            tested += 1
            if len(intervals) > 1:
                obstructed += 1
                if not recorded and len(examples) < 8:
                    examples.append(dict(origin_mm=point.tolist(), solid_intervals_mm=intervals))
                    recorded = True
    if not tested:
        raise ValueError("No unambiguous draw lines")
    return dict(axis=direction.tolist(), min_draft_deg=float(min_draft_deg),
                planar_projection=_planar_projection(body, direction),
                tested_lines=tested, skipped_lines=skipped, obstructed_lines=obstructed,
                low_draft_area_mm2=low_area, examples=examples,
                method="Per-face samples with B-Rep crossings. Intervals in mm from origin_mm along axis. "
                       "Low absolute draft area estimated by triangle weighting. Sampling can miss obstructions.")
