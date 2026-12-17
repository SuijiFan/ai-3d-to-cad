"""Static support on a level XY plane under gravity along -Z."""

import numpy as np
from scipy.spatial import ConvexHull, QhullError

from .design_audit import _number
from .design_plan import SupportCase
from .static_load import _link_masses


_CONTACT_BAND_MM = 0.01


def audit_support(parts, frames, spec) -> dict:
    """Use transformed STL vertices and solid masses plus attached point loads."""
    if not parts:
        raise ValueError("Expected at least one support candidate")
    case = SupportCase.model_validate(spec)
    grams, centers = _link_masses(parts, case)
    total = _number(sum(grams.values()))
    moment = np.zeros(3)
    vertices = {}
    for name, solid in parts.items():
        frame = frames.get(name, np.eye(4))
        r, t = frame[:3, :3], frame[:3, 3]
        moment += grams[name] * (r @ centers[name] + t)
        vertices[name] = solid.to_mesh64().vert_properties[:, :3] @ r.T + t
    com = moment / total
    if not np.isfinite(com).all():
        raise ValueError("Invalid assembly center of mass")
    ground = _number(min(v[:, 2].min() for v in vertices.values()))
    contacts = {k: v[v[:, 2] <= ground + _CONTACT_BAND_MM, :2] for k, v in vertices.items()}
    report = dict(mass_g=total, com_mm=com.tolist(), ground_z_mm=ground,
                  contact_band_mm=_CONTACT_BAND_MM, min_margin_mm=case.min_margin_mm,
                  contact_parts=sorted(k for k, points in contacts.items() if len(points)))
    xy = np.unique(np.vstack(list(contacts.values())), axis=0)
    try:
        hull = ConvexHull(xy)
    except QhullError:
        return dict(report, passed=False, margin_mm=None, hull_xy_mm=[],
                    failure="Contact points do not span a support polygon")

    # Qhull's supporting lines use outward unit normals. Inside is negative.
    signed = hull.equations[:, :2] @ com[:2] + hull.equations[:, 2]
    margin = _number(-signed.max())
    passed = margin >= case.min_margin_mm
    return dict(report, passed=passed, margin_mm=margin, hull_xy_mm=xy[hull.vertices].tolist(),
                failure=None if passed else "Insufficient static support margin")
