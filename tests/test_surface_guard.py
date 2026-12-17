"""Local geometric checks independent of the large Tripo fixtures."""

import numpy as np
import trimesh

from tripo_prod.config import OptimizationConfig
from tripo_prod.primitives import (
    PrimitivePatch, _guard_projection, _supports_quadric, fit_and_regularize_primitives,
)


def test_small_draft_survives_canonical_snap():
    panel = trimesh.creation.box(extents=[100, 70, 22]).subdivide().subdivide()
    _, y, z = panel.vertices.T.copy()
    # Affine shear keeps all six faces exactly planar, including the sides.
    panel.vertices[:, 2] = z + y * 0.025
    result, model, meta = fit_and_regularize_primitives(
        panel, OptimizationConfig(seat_ground=False), resolved_mode="hard-surface")
    assert meta["surface_guard"]["rejected_snaps"] >= 2
    assert meta["counts"]["plane"] == 6
    assert result.is_volume
    np.testing.assert_allclose(result.vertices, panel.vertices, atol=1e-9)
    assert all(p.rms_after < 1e-8 for p in model.patches.values())


def test_small_control_is_not_a_ball_on_a_large_panel():
    mesh = trimesh.creation.cylinder(radius=9., height=9., sections=96)
    ball = PrimitivePatch(0, "sphere", np.arange(len(mesh.faces)), mesh.area,
                          params=dict(center=np.zeros(3), radius=9., outward=True))
    # Even with an optimistic point fit, the flat caps disagree with radial normals.
    assert not _supports_quadric(ball, mesh.triangles_center, mesh.face_normals, mesh.area_faces, 700.)
    sphere = trimesh.creation.icosphere(subdivisions=2, radius=9.)
    ball.face_indices = np.arange(len(sphere.faces))
    assert _supports_quadric(ball, sphere.triangles_center, sphere.face_normals, sphere.area_faces, 700.)
    ball.rms_before = .48
    assert not _supports_quadric(ball, sphere.triangles_center, sphere.face_normals, sphere.area_faces, 700.)


def test_local_rollback_does_not_hide_new_crease_or_erase_good_fit():
    v = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, .02]], float)
    faces = np.array([[0, 1, 2], [1, 3, 2]])
    mesh = trimesh.Trimesh(np.vstack((v, v + [3, 0, 0])), np.vstack((faces, faces+4)), process=False)
    props = dict(normal=np.array([0., 0., 1.]), offset=0.)
    patches = {i: PrimitivePatch(i, "plane", np.array([2*i, 2*i+1]), 1., rms_before=1.,
                                 params=props.copy()) for i in range(2)}
    proposal = mesh.vertices.copy()
    proposal[3, 2] = 1.0  # a formerly smooth edge would disappear from a re-thresholded NNI
    proposal[7, 2] = 0.
    ids = {0: np.arange(4), 1: np.arange(4, 8)}
    result, count = _guard_projection(mesh, proposal, patches, np.repeat([0, 1], 2), ids,
                                      {i: props for i in patches}, 28.)
    assert count == 1
    np.testing.assert_equal(result[:4], v)
    assert result[7, 2] == 0.


def test_legitimate_denoising_remains_active():
    panel = trimesh.creation.box(extents=[90, 70, 20])
    for _ in range(4):
        panel = panel.subdivide()
    rng = np.random.default_rng(33)
    panel.vertices += rng.normal(size=panel.vertices.shape) * 0.015
    result, _, meta = fit_and_regularize_primitives(panel, OptimizationConfig(seat_ground=False))
    assert result.is_volume
    assert meta["plane_rms_after_mm"] < .2 * meta["plane_rms_before_mm"]
    np.testing.assert_array_equal(panel.faces, result.faces)


def test_short_ridge_keeps_its_crest():
    panel = trimesh.creation.box([100., 60., 10.]).apply_translation([0., 0., 5.])
    for _ in range(5):
        panel = panel.subdivide()
    x, y, z = panel.vertices.T
    crest = (abs(x) < 1e-8) & (abs(y) < 12) & (z > 9)
    panel.vertices[crest, 2] += 1.1
    result, _, _ = fit_and_regularize_primitives(panel, OptimizationConfig(mode="hard-surface"))
    np.testing.assert_allclose(result.vertices[crest, 2], 11.1, atol=1e-6)


def test_cone_fit_uses_local_feature_scale():
    mesh = trimesh.creation.revolve(np.array([[0, 0], [1.5, 0], [1.5, 160],
                                             [4, 160], [2, 164], [0, 164]]), sections=64)
    x, y, z = mesh.vertices.T.copy()
    mesh.vertices[:, :2] *= (1 + .045 * np.cos(5 * np.arctan2(y, x)))[:, None]
    result, _, _ = fit_and_regularize_primitives(mesh, OptimizationConfig(mode="hard-surface"))
    ring = (z == 164) & (x*x + y*y > 1)
    radii = np.linalg.norm(result.vertices[ring, :2], axis=1)
    assert np.ptp(radii) > .16


def test_projection_preserves_clearance_between_shells():
    panel = trimesh.creation.box([100., 60., 10.]).apply_translation([0., 0., 5.])
    for _ in range(4):
        panel = panel.subdivide()
    top = panel.vertices[:, 2] == 10
    panel.vertices[top, 2] += .4 * np.sin(np.pi * panel.vertices[top, 0] / 25)
    boss = trimesh.creation.box([4., 4., 5.]).apply_translation([-12.5, 0., 12.4])
    mesh = trimesh.util.concatenate([panel, boss])
    result, _, _ = fit_and_regularize_primitives(mesh, OptimizationConfig(mode="hard-surface"))
    np.testing.assert_allclose(result.vertices, mesh.vertices, atol=1e-8)
