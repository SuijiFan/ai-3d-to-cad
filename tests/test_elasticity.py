"""Independent checks of the solid element, assembly and pressure quadrature."""

from itertools import permutations

import numpy as np

from benchmarks.skate_elasticity import _pad_load, cantilever
from tripo_prod.elasticity import quadratic, refine, refine_marked, solve, surface, von_mises


def test_exact_quadratic_bending():
    check = cantilever()
    assert np.isclose(check["fe_tip_mm"], 4/9) and check["max_error_mm"] < 1e-7


def test_affine_tension_and_conforming_refinement():
    nodes = np.indices((2, 2, 2)).reshape(3, -1).T * [4., 2., 2.]
    tets = np.array([[0, i, i+j, 7] for i, j, k in permutations((1, 2, 4))])
    x, e = quadratic(nodes, tets)
    for level in range(4):
        if level == 1:
            x, e = refine(x, e)
        elif level == 2:
            x, e = refine_marked(x, e, np.arange(0, len(e), 7))
        elif level == 3:
            x, e = refine_marked(x, e, np.arange(0, len(e), 5), longest=True)
        loads = np.zeros_like(x)
        area = 0.
        for face in surface(e):
            a, b, c = x[face[:3]]
            da = np.linalg.norm(np.cross(b-a, c-a))/2
            area += da
            if np.all(x[face, 0] == 4):
                loads[face[3:], 0] += da/3
        assert np.isclose(area, 40)
        u, r, s, v = solve(x, e, x[:, 0] == 0, loads, 1000., 0.)
        assert np.allclose(u[:, 0], x[:, 0]/1000) and np.allclose(u[:, 1:], 0)
        assert np.isclose(v.sum(), 16) and np.allclose(r.sum(axis=0), [-4, 0, 0])
        assert np.allclose(s[:, :, 0], 1) and np.allclose(s[:, :, 1:], 0)


def test_planar_pressure_preserves_resultant_and_centre():
    # Full disk inside a square, represented by two quadratic triangles.
    nodes = np.array([[x, y-68., -1.4] for x in (-5., 5.) for y in (-5., 5.)])
    x, _ = quadratic(nodes, np.array([[0, 1, 2, 3]]))
    faces = np.array([[0, 1, 2, 4, 5, 7], [1, 2, 3, 7, 8, 9]])
    force = _pad_load(x, faces, 0.)
    assert np.isclose(force.sum(), np.pi*4.6**2, rtol=5e-5)
    assert np.allclose(force @ x / force.sum(), [0, -68., -1.4])


def test_hydrostatic_and_shear_invariants():
    stress = np.array([[5., 5., 5., 0., 0., 0.], [0., 0., 0., 1., 0., 0.]])
    assert np.allclose(von_mises(stress), [0., np.sqrt(3)])


def test_material_and_mesh_rejections():
    x, e = quadratic(np.zeros((4, 3)), np.array([[0, 1, 2, 3]]))
    for young, nu in [(1000., .3), (-1., .25), (2000., .5)]:
        try:
            solve(x, e, np.zeros(len(x), dtype=bool), np.zeros_like(x), young, nu)
        except ValueError:
            continue
        raise AssertionError("Invalid element or elastic constants accepted")
