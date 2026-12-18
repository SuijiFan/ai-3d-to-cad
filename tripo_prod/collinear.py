"""Retriangulate strictly collinear faces without changing vertex coordinates."""
import numpy as np


def retriangulate(mesh, fixed):
    """Stage every flip before applying any of them, preserving face positions."""
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    fixed = np.asarray(fixed)
    if fixed.shape != (len(v),) or fixed.dtype != bool:
        raise ValueError("invalid_fixed_mask")
    flat = []
    for start in range(0, len(f), 65536):
        a, b, c = v[f[start:start+65536]].transpose(1, 0, 2)
        zero = (np.cross(b-a, c-a) == 0).all(axis=1)
        flat.extend((start+np.flatnonzero(zero)).tolist())
    if not flat:
        return []

    # Only index the fans of vertices on degenerate faces.
    marked = np.zeros(len(v), bool)
    marked[f[flat]] = True
    fans = {i: set() for i in np.flatnonzero(marked)}
    for pos in np.flatnonzero(marked[f]):
        fans[f.flat[pos]].add(int(pos//3))

    used, diagonals, changes = set(), set(), []
    for i in flat:
        tri = v[f[i]]
        k = np.linalg.norm(np.roll(tri, -1, axis=0)-tri, axis=1).argmax()
        a, b, c = np.roll(f[i], -k).tolist()
        edge = v[b]-v[a]
        if not 0 < (v[c]-v[a]) @ edge < edge @ edge:
            raise ValueError("invalid_collinear_split")
        adjacent = (fans[a] & fans[b]) - {i}
        if len(adjacent) != 1:
            raise ValueError("ambiguous_collinear_neighbor")
        j, = adjacent
        other = f[j].tolist()
        d = other[(other.index(b)+2) % 3]
        if other[(other.index(b)+1) % 3] != a or len({a, b, c, d}) != 4:
            raise ValueError("invalid_collinear_neighbor")
        if fixed[[a, b, c, d]].any():
            raise ValueError("protected_collinear_face")
        diagonal = tuple(sorted((c, d)))
        if i in used or j in used or diagonal in diagonals or any(d in f[t] for t in fans[c]):
            raise ValueError("conflicting_collinear_flip")

        # Split the reverse neighbour (b, a, d) at c on its side ab.
        after = [[a, d, c], [c, d, b]]
        x, y, z = v[[other, *after]].transpose(1, 0, 2)
        old, first, second = np.cross(y-x, z-x)
        if not (first @ old > 0 and second @ old > 0):
            raise ValueError("degenerate_collinear_neighbor")
        used.update((i, j))
        diagonals.add(diagonal)
        changes.append(dict(faces=[i, j], before=f[[i, j]].tolist(), after=after))

    rows = [i for change in changes for i in change["faces"]]
    mesh.faces[rows] = [face for change in changes for face in change["after"]]
    return changes
