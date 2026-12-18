"""Find contacts beyond an indexed mesh's shared vertices and edges."""
import numpy as np
from scipy.spatial import cKDTree

try:
    from numba import njit
except ImportError:  # The same traversal also works on small fixtures without JIT.
    def njit(fn):
        return fn


@njit
def _side(v, i, j, k, m):
    x, y, z = v[i]
    u, w, t = v[j, 0]-x, v[j, 1]-y, v[j, 2]-z
    r, s, h = v[k, 0]-x, v[k, 1]-y, v[k, 2]-z
    dx, dy, dz = v[m, 0]-x, v[m, 1]-y, v[m, 2]-z
    p, q, l, g, e, f = w*h*dx, t*s*dx, t*r*dy, u*h*dy, u*s*dz, w*r*dz
    det = p-q+l-g+e-f
    if abs(det) <= 1e-12*(abs(p)+abs(q)+abs(l)+abs(g)+abs(e)+abs(f)):
        return 0
    return 1 if det > 0 else -1


@njit
def _separated(v, a, b):
    # A separating face plane may contain shared vertices.
    i, j, k = a
    side = 0
    for m in b:
        if m != i and m != j and m != k:
            sign = _side(v, i, j, k, m)
            if not sign or side == -sign:
                return False
            side = sign
    return side != 0


@njit
def _possible(v, a, b):
    if _separated(v, a, b) or _separated(v, b, a):
        return False
    for i in range(3):
        for j in range(3):
            if a[i] == b[j]:
                o, u, w = a[i], a[i-2], a[i-1]
                p, q = b[j-2], b[j-1]
                # A ray in both cones implies a nonnegative dependence
                # of (u, w, -p, -q) relative to o. Opposite signs of
                # its signed minors rule out any such dependence.
                x = _side(v, o, u, w, p)-_side(v, o, u, w, q)
                y = _side(v, o, p, q, w)-_side(v, o, p, q, u)
                return x*y >= 0
    return True


@njit
def _turn(v, i, j, k, d):
    p = (v[j, d]-v[i, d])*(v[k, d-1]-v[i, d-1])
    q = (v[j, d-1]-v[i, d-1])*(v[k, d]-v[i, d])
    if abs(p-q) <= 1e-12*(abs(p)+abs(q)):
        return 0
    return 1 if p > q else -1


@njit
def _outside(v, a, b):
    # An edge of A may separate coplanar triangles in projection even
    # when neither of the two supporting planes separates them in 3D.
    for d in range(3):
        side = _turn(v, a[0], a[1], a[2], d)
        if not side:
            continue
        for r in range(3):
            i, j = a[r-1], a[r]
            for k in b:
                if k != i and k != j and _turn(v, i, j, k, d) != -side:
                    break
            else:
                return True
    return False


@njit
def _candidates(v, f, order, offset):
    lo = np.full((2*offset, 3), np.inf)
    hi = np.full((2*offset, 3), -np.inf)
    for k, i in enumerate(order):
        for a in f[i]:
            for d in range(3):
                lo[offset+k, d] = min(lo[offset+k, d], v[a, d])
                hi[offset+k, d] = max(hi[offset+k, d], v[a, d])
    for k in range(offset-1, 0, -1):
        for d in range(3):
            lo[k, d] = min(lo[2*k, d], lo[2*k+1, d])
            hi[k, d] = max(hi[2*k, d], hi[2*k+1, d])
    stack = np.empty(64, np.int64)
    pairs = []
    for k, i in enumerate(order):
        stack[0] = 1
        n = 1
        while n:
            n -= 1
            q = stack[n]
            for d in range(3):
                if lo[k+offset, d] > hi[q, d] or hi[k+offset, d] < lo[q, d]:
                    break
            else:
                if q < offset:
                    stack[n] = 2*q
                    stack[n+1] = 2*q+1
                    n += 2
                else:
                    j = order[q-offset]
                    if (i < j and _possible(v, f[i], f[j]) and not _outside(v, f[i], f[j])
                            and not _outside(v, f[j], f[i])):
                        pairs.append((i, j))
    return pairs


def _sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def _cross(a, b):
    return tuple(a[i-2]*b[i-1]-a[i-1]*b[i-2] for i in range(3))


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def _overlap(a, b):
    # Triangle vs triangle or opposite segment. Test in-plane edge normals
    # as well, since all edge cross products can be parallel for flat faces.
    u, v = [[_sub(t[i], t[i-1]) for i in range(len(t))] for t in (a, b)]
    normal = _cross(u[0], u[1])
    axes = [normal, _cross(v[0], v[1])]
    axes.extend(_cross(p, q) for p in u for q in v)
    axes.extend(_cross(normal, p) for p in u+v)
    for axis in axes:
        s, t = [[_dot(axis, p) for p in tri] for tri in (a, b)]
        if min(s) > max(t) or max(s) < min(t):
            return False
    return True


def _exact(vertices, left, right):
    common = set(left).intersection(right)
    if len(common) == 3:
        return True
    ids = sorted(set(left).union(right))
    # Each denominator is a power of two. A common scale gives exact
    # comparisons even for contacts smaller than one binary32 ULP.
    ratios = [float(x).as_integer_ratio() for x in vertices[ids].flat]
    scale = max(q for _, q in ratios)
    xyz = iter(p*(scale//q) for p, q in ratios)
    points = dict(zip(ids, zip(xyz, xyz, xyz)))
    a, b = [[points[i] for i in f if i not in common] for f in (left, right)]
    if len(common) == 2:
        x, y = [points[i] for i in common]
        edge = _sub(y, x)
        n = _cross(edge, _sub(a[0], x))
        d = _sub(b[0], x)
        return _dot(n, d) == 0 and _dot(n, _cross(edge, d)) > 0
    if common:
        # Any intersection continuing past a shared point must reach
        # at least one of the two opposite edges.
        origin = [points[common.pop()]]
        return _overlap(origin+a, b) or _overlap(origin+b, a)
    return _overlap(a, b)


def intersections(vertices, faces):
    """Return sorted pairs of intersecting face IDs. Count zero-gap touches."""
    v = np.ascontiguousarray(vertices, dtype=float)
    f = np.ascontiguousarray(faces, dtype=np.int64)
    if not len(f) or not np.isfinite(v).all() or f.min() < 0 or f.max() >= len(v):
        raise ValueError("invalid_contact_mesh")
    centers = np.empty((len(f), 3))
    for start in range(0, len(f), 65536):
        sl = slice(start, start+65536)
        a, b, c = v[f[sl]].transpose(1, 0, 2)
        if (np.cross(b-a, c-a) == 0).all(axis=1).any():
            raise ValueError("degenerate_contact_face")
        centers[sl] = (a+b+c)/3
    order = cKDTree(centers, leafsize=8).indices
    pairs = _candidates(v, f, order, 1 << (len(f)-1).bit_length())
    return sorted((int(i), int(j)) for i, j in pairs if _exact(v, f[i], f[j]))


def _triangle_gap(a, b):
    """Separation along possible shortest feature-to-feature directions."""
    u, w = [np.roll(t, -1, axis=0)-t for t in (a, b)]
    d = a[:, None]-b[None, :]
    # Face normals, edge-edge, vertex-vertex, and vertex-edge normals.
    axes = np.vstack([np.cross(u[0], u[1]), np.cross(w[0], w[1]),
                      np.cross(u[:, None], w).reshape(-1, 3), d.reshape(-1, 3),
                      np.cross(u[:, None], np.cross(d, u[:, None])).reshape(-1, 3),
                      np.cross(w, np.cross(d, w)).reshape(-1, 3)])
    length = np.linalg.norm(axes, axis=1)
    axes = axes[length > 0]/length[length > 0, None]
    projections = (d.reshape(9, 3) @ axes.T)
    return float(max(0., projections.min(0).max(), -projections.max(0).min()))


def wall_rays(after, wall, axes, direction, minimum):
    # A supporting plane alone cannot demonstrate a finite opposing wall.
    edges = np.roll(wall, -1, axis=1)-wall
    inside = (np.cross(edges, after[:, None, None]-wall) @ direction >= 0).all(axis=2)
    dist = ((wall[:, 0]-after[:, None])*axes).sum(axis=2)/(axes @ direction)
    rays = np.where(inside, dist, np.inf).min(axis=1)
    if not np.isfinite(rays).all() or rays.min() < minimum:
        raise ValueError("cluster_wall")
    return rays


def fan_clearance(mesh, fan, targets, *, external_only=False):
    """Check against non-incident faces, optionally outside a single graph patch."""
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    exclude = set(fan) if external_only else set()
    # An actual target gives an upper bound for pruning distant AABBs.
    best = min(_triangle_gap(v[f[i]], v[f[j]]) for i in fan for j in targets)
    lower = v[f[fan]].min(axis=(0, 1))-best
    upper = v[f[fan]].max(axis=(0, 1))+best
    for start in range(0, len(f), 65536):
        tri = v[f[start:start+65536]]
        near = ((tri.max(1) >= lower) & (tri.min(1) <= upper)).all(axis=1)
        for j in start+np.flatnonzero(near):
            if j in exclude:
                continue
            for i in fan:
                if not set(f[i]).intersection(f[j]):
                    best = min(best, _triangle_gap(v[f[i]], v[f[j]]))
    return best
