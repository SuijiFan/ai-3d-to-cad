"""Small-strain isotropic 3-D elasticity on straight-sided 10-node tetrahedra."""

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu


_I, _J = np.triu_indices(4, 1)  # Local edge order 01, 02, 03, 12, 13, 23.
_G = (1 - 1 / np.sqrt(5)) / 4 + np.eye(4) / np.sqrt(5)


def quadratic(points, cells):
    """Share edge midpoints between adjoining linear tetrahedra."""
    edges, ids = np.unique(np.sort(cells[:, np.stack((_I, _J), 1)].reshape(-1, 2)),
                           axis=0, return_inverse=True)
    nodes = np.vstack([points, points[edges].mean(axis=1)])
    return nodes, np.column_stack((cells, ids.reshape(-1, 6) + len(points))).astype(np.int32)


def refine(nodes, cells):
    """Bisect each edge. Split the central octahedron along its shortest diagonal."""
    options = [[0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
               [0, 2, 1, 3, 5, 4, 6, 7, 9, 8],
               [0, 3, 2, 1, 6, 5, 4, 9, 8, 7]]
    d = nodes[cells[:, 4:7]] - nodes[cells[:, [9, 8, 7]]]
    order = np.asarray(options)[np.argmin(np.sum(d*d, axis=2), axis=1)]
    reordered = np.take_along_axis(cells, order, axis=1)
    pattern = [[0, 4, 5, 6], [1, 4, 7, 8], [2, 5, 7, 9], [3, 6, 8, 9],
               [4, 9, 5, 6], [4, 9, 6, 8], [4, 9, 8, 7], [4, 9, 7, 5]]
    return quadratic(nodes, reordered[:, pattern].reshape(-1, 4))


def refine_marked(nodes, cells, marked, *, longest=False):
    """Bisect marked edges in global order, including the neighbour's side."""
    edges = cells[marked, 4:]
    if longest:
        delta = nodes[cells[marked][:, _I]] - nodes[cells[marked][:, _J]]
        edges = edges[np.arange(len(marked)), np.argmax(np.sum(delta**2, axis=2), axis=1)]
    split = np.unique(edges)
    flags = np.isin(cells[:, 4:], split)
    touched = flags.any(axis=1)
    children = []
    for cell, mask in zip(cells[touched], flags[touched]):
        pieces = [tuple(cell[:4])]
        for midpoint, a, b in sorted(zip(cell[4:][mask], cell[_I[mask]], cell[_J[mask]])):
            refined = []
            for tet in pieces:
                if a in tet and b in tet:
                    for end in (a, b):
                        refined.append(tuple(midpoint if v == end else v for v in tet))
                else:
                    refined.append(tet)
            pieces = refined
        children.extend(pieces)
    corners = np.vstack((cells[~touched, :4], np.array(children).reshape(-1, 4)))
    used, ids = np.unique(corners, return_inverse=True)
    return quadratic(nodes[used], ids.reshape(-1, 4))


def surface(cells):
    """Return corner and edge nodes of the free triangular faces."""
    faces = cells[:, [[0, 1, 2, 4, 5, 7], [0, 1, 3, 4, 6, 8],
                      [0, 2, 3, 5, 6, 9], [1, 2, 3, 7, 8, 9]]].reshape(-1, 6)
    _, idx, count = np.unique(np.sort(faces[:, :3]), axis=0, return_index=True, return_counts=True)
    if np.any(count > 2):
        raise ValueError("Nonmanifold tetrahedral mesh")
    return faces[idx[count == 1]]


def _strain(grad, bary):
    # Engineering shear strains [xx, yy, zz, xy, yz, zx].
    deriv = np.concatenate(((4*bary-1)[None, :, None]*grad,
                            4*(bary[_I, None]*grad[:, _J] + bary[_J, None]*grad[:, _I])), axis=1)
    b = np.zeros((len(grad), 6, 30))
    for i in range(3):
        j = (i+1) % 3
        b[:, i, i::3] = b[:, 3+i, j::3] = deriv[:, :, i]
        b[:, 3+i, i::3] = deriv[:, :, j]
    return b


def solve(nodes, cells, fixed, loads, young_mpa, poisson):
    """Return nodal displacements, reactions, four Gauss-point stresses and cell volumes."""
    if not (0 < young_mpa < np.inf and -1 < poisson < .5):
        raise ValueError("Expected positive modulus and -1 < Poisson ratio < 0.5")
    mu = young_mpa / (2*(1+poisson))
    c = mu*np.diag([2., 2., 2., 1., 1., 1.])
    c[:3, :3] += 2*mu*poisson/(1-2*poisson)
    delta = nodes[cells[:, 1:4]] - nodes[cells[:, :1]]
    volume = np.abs(np.linalg.det(delta)) / 6
    if not np.all(volume > 0):
        raise ValueError("Degenerate tetrahedron")
    inv = np.linalg.inv(delta).transpose(0, 2, 1)
    grad = np.concatenate((-inv.sum(axis=1, keepdims=True), inv), axis=1)
    dof = (3*cells[:, :, None] + np.arange(3, dtype=np.int32)).reshape(-1, 30)
    stiffness = np.empty((len(cells), 30, 30))
    for start in range(0, len(cells), 2048):
        sl = slice(start, start+2048)
        k = stiffness[sl]
        k.fill(0)
        for bary in _G:
            b = _strain(grad[sl], bary)
            k += b.transpose(0, 2, 1) @ (c @ b)
        k *= volume[sl, None, None] / 4
    k = coo_matrix((stiffness.ravel(), (np.repeat(dof, 30, axis=1).ravel(),
                                        np.tile(dof, (1, 30)).ravel())), shape=(nodes.size, nodes.size)).tocsr()
    del stiffness
    free = ~np.repeat(fixed, 3)
    u = np.zeros(nodes.size)
    # With the rigid modes clamped, the reduced matrix is positive definite.
    # Diagonal pivots avoid large fill from row exchanges on thin curved shells.
    reduced = k[free][:, free].tocsc()
    lu = splu(reduced, permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0,
              options={"SymmetricMode": True})
    u[free] = lu.solve(loads.ravel()[free])
    del lu, reduced
    if not np.isfinite(u).all():
        raise ValueError("Singular stiffness matrix")
    reaction = (k @ u - loads.ravel()).reshape(-1, 3)
    stress = np.stack([(c @ _strain(grad, bary) @ u[dof, None])[:, :, 0] for bary in _G], axis=1)
    return u.reshape(-1, 3), reaction, stress, volume


def von_mises(stress):
    normal = stress[..., :3]
    return np.sqrt(.5*np.sum((normal-np.roll(normal, 1, axis=-1))**2, axis=-1)
                   + 3*np.sum(stress[..., 3:]**2, axis=-1))
