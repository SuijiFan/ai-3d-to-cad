"""Planar wall limits for XY registration of a seated polygonal lip."""

import math


EPS = 1e-6


def _band(solid, low, high):
    """Vertices and edge crossings of each planar face in the lip height range."""
    faces = {}
    for face in solid.Faces():
        points = [v.Center() for v in face.Vertices()]
        if max(p.z for p in points) <= low+EPS or min(p.z for p in points) >= high-EPS:
            continue
        clipped = [p for p in points if low-EPS <= p.z <= high+EPS]
        for edge in face.Edges():
            a, b = edge.startPoint(), edge.endPoint()
            for z in (low, high):
                if min(a.z, b.z) < z < max(a.z, b.z):
                    clipped.append(a + (b-a)*((z-a.z)/(b.z-a.z)))
        faces[face] = clipped
    if not faces:
        raise ValueError("No material in the lip height range")
    return faces


def _walls(faces, solid, z, *, outer=False, down=False):
    # Trace the inner wire of a horizontal shoulder to the adjacent side faces.
    rings = [f for f in solid.Faces() if len(f.innerWires()) == 1
             and all(abs(v.Center().z-z) <= EPS for v in f.Vertices())
             and abs(f.normalAt().z - (-1 if down else 1)) <= EPS]
    if len(rings) != 1:
        raise ValueError("Expected one horizontal shoulder around a single opening")
    walls = {}
    for edge in rings[0].innerWires()[0].Edges():
        adjacent = [f for f in faces if edge in f.Edges()]
        if len(adjacent) != 1:
            raise ValueError("Ambiguous shoulder edge")
        face = adjacent[0]
        n = face.normalAt()
        length = math.hypot(n.x, n.y)
        if length < EPS or face in walls:
            raise ValueError("Expected one side plane per shoulder edge")
        walls[face] = (edge.startPoint(), n*((1 if outer else -1)/length))

    # Every side of a convex channel supports the other sides. Other material
    # must remain outside the cavity throughout this band (e.g. no inward rib).
    for face, points in faces.items():
        if outer or face in walls:
            if any((p-a).dot(n) > EPS for a, n in walls.values() for p in points):
                raise ValueError("Expected a convex polygonal profile")
        elif not any(all((p-a).dot(n) >= -EPS for p in points) for a, n in walls.values()):
            raise ValueError("Unexpected material inside the opening")
    return walls.values()


def lip_stops(upper, base, lugs=()):
    """Return n·shift <= clearance_mm for the seated lip. No stroke or load check."""
    lugs = tuple(lugs)
    for solid in (upper, base, *lugs):
        if (len(solid.Solids()) != 1 or not solid.isValid() or solid.Volume() <= 0
                or any(f.geomType() != "PLANE" for f in solid.Faces())
                or any(e.geomType() != "LINE" for e in solid.Edges())):
            raise ValueError("Expected one planar solid with straight edges per blank")
    low = min(v.Center().z for v in upper.Vertices())
    high = max(v.Center().z for v in base.Vertices())
    if high-low <= EPS:
        raise ValueError("No raised lip above the shell rim")
    lip = _band(base, low, high)
    _walls(lip, base, low, outer=True)
    result = []

    def add(prefix, planes, bands, sign):
        points = [p for band in bands for group in band.values() for p in group]
        for i, (a, n) in enumerate(planes, 1):
            # The normal is scaled by its XY length. The Z component accounts
            # for draft, including different slopes of the two mating parts.
            gap = min((a-p).dot(n) for p in points)
            result.append(dict(name=f"{prefix}_{i}", nx=sign*n.x, ny=sign*n.y, clearance_mm=gap))

    add("shell", _walls(_band(upper, low, high), upper, low, down=True), [lip], 1)
    if lugs:
        # For stationary lugs it is the containing opening that moves.
        add("lug", _walls(lip, base, high), [_band(s, low, high) for s in lugs], -1)
    return result
