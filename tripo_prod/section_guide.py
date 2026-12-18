"""Registered engineering sections for an otherwise unobservable puncture profile."""
import json
from pathlib import Path

import numpy as np

from .cluster_profile import _basis


def _numbers(value, shape):
    a = np.asarray(value, dtype=object)
    if a.shape != shape or not all(type(n) in (int, float) for n in a.flat):
        raise ValueError("invalid_section_numbers")
    a = a.astype(float)
    if not np.isfinite(a).all():
        raise ValueError("invalid_section_numbers")
    return a


def load_sections(plan, source_sha256, size_mm):
    """Validate the entire plan before any output, including unused entries."""
    if isinstance(plan, Path):
        plan = json.loads(plan.read_bytes())
    if not isinstance(plan, dict) or set(plan) != {"source_sha256", "size_mm", "sections"}:
        raise ValueError("invalid_section_plan")
    if plan["source_sha256"] != source_sha256 or float(_numbers(plan["size_mm"], ())) != size_mm:
        raise ValueError("section_source_mismatch")
    rows = plan["sections"]
    if not isinstance(rows, list) or not rows:
        raise ValueError("invalid_section_plan")
    ids = set()
    for row in rows:
        if not isinstance(row, dict) or set(row) != {
                "id", "center_mm", "normal", "u_axis", "section_mm", "registration_mm"}:
            raise ValueError("invalid_section_fields")
        name = row["id"]
        if not isinstance(name, str) or not name.strip() or name in ids:
            raise ValueError("invalid_section_id")
        ids.add(name)
        _numbers(row["center_mm"], (3,))
        axes = _numbers([row["normal"], row["u_axis"]], (2, 3))
        if np.max(abs(axes @ axes.T-np.eye(2))) > 1e-6:
            raise ValueError("invalid_section_axes")
        points = row["section_mm"]
        if not isinstance(points, list) or not 2 <= len(points) <= 64:
            raise ValueError("invalid_section_profile")
        x, h = _numbers(points, (len(points), 2)).T
        if not x[0] < 0 < x[-1] or (np.diff(x) <= 0).any() or h[0] or h[-1]:
            raise ValueError("invalid_section_profile")
        if not 0 < float(_numbers(row["registration_mm"], ())) <= .01:
            raise ValueError("invalid_section_registration")
    return plan


def fit_section(v, tips, support, rim, frame, origin, scale, sections):
    """Subtract the specified section. Only the smooth substrate may be fitted."""
    axis = frame[2]
    matches = []
    for row in sections:
        distance = np.linalg.norm((v[tips]-row["center_mm"]) @ frame[:2].T, axis=1)
        if distance.min() <= .75*scale and np.linalg.norm(axis-row["normal"]) <= .001:
            matches.append(row)
    if len(matches) != 1:
        raise ValueError("ambiguous_section" if matches else "missing_section")
    row = matches[0]
    center, u = np.array(row["center_mm"]), np.array(row["u_axis"])
    knots, heights = np.array(row["section_mm"]).T
    reg = row["registration_mm"]
    # The registration allowance covers both transverse and vertical offsets.
    uncertainty = reg*(1+np.max(abs(np.diff(heights)/np.diff(knots))))
    if uncertainty > .01:
        raise ValueError("uncertain_section_registration")
    coords = (np.vstack([v[support], v[tips], center])-origin) @ frame.T
    xy, z = coords[:, :2], coords[:, 2]
    transverse = frame[:2] @ u
    offsets = (xy-xy[-1]) @ (transverse/np.linalg.norm(transverse))
    profile = np.interp(offsets, knots, heights)
    n = len(support)
    if heights.any() and not np.any(profile[n:-1]):
        raise ValueError("section_misses_damage")
    basis = _basis(xy/scale)
    # Cross-check the drawing datum before anchoring the smooth base to it.
    background = z[:n]-profile[:n]
    predicted = np.linalg.lstsq(basis[:n], background, rcond=None)[0]
    center_error = abs(basis[-1] @ predicted-z[-1])
    reduced = basis[:, 1:]-basis[-1, 1:]
    a, query = reduced[:n], reduced[n:-1]
    outside = ~np.isin(support, rim)
    if outside.sum() < 20 or np.linalg.cond(a[outside]) > 50:
        raise ValueError("unsupported_section_collar")
    background -= z[-1]
    test = np.linalg.lstsq(a[outside], background[outside], rcond=None)[0]
    rim_error = np.max(abs(a[~outside] @ test-background[~outside]))
    weights = np.linalg.pinv(a)
    coeff = weights @ background
    misses = background-a @ coeff
    limit = min(.015, .01*scale)
    if max(rim_error, np.max(abs(misses)), center_error) > limit:
        raise ValueError("section_conflict")
    leverage = (a*weights.T).sum(axis=1)
    if leverage.max() >= 1-1e-8:
        raise ValueError("unsupported_section_collar")
    sensitivity = np.maximum(abs(query @ (coeff-test)),
                             np.max(abs((query @ weights)*(misses/(1-leverage))), axis=1))
    if sensitivity.max() > .006*scale:
        raise ValueError("unstable_section_base")
    travel = z[-1]+query @ coeff+profile[n:-1]-z[n:-1]
    coeff = np.r_[z[-1]-basis[-1, 1:] @ coeff, coeff]
    evidence = dict(model="cluster_section", section_id=row["id"],
                    fit_rms_mm=float(np.sqrt(np.mean(misses**2))), rim_test_max_mm=float(rim_error),
                    base_max_error_mm=float(np.max(abs(misses))), center_error_mm=float(center_error),
                    registration_effect_mm=float(uncertainty), profile_offsets_mm=profile[n:-1].tolist(),
                    base_coefficients_mm=coeff.tolist(), base_frame=frame.tolist(), base_origin_mm=origin.tolist())
    return travel, sensitivity, evidence


def section_frame(row, fit):
    axis = np.array(fit["base_frame"][2])
    along = np.cross(axis, row["u_axis"])
    along /= np.linalg.norm(along)
    return np.stack([np.cross(along, axis), along, axis])


def design_height(xy, row, fit):
    frame = section_frame(row, fit)
    origin = np.array(row["center_mm"])-fit["base_origin_mm"]
    local = (xy @ frame[:2]+origin) @ np.array(fit["base_frame"]).T
    height = _basis(local[:, :2]/fit["radius_mm"]) @ fit["base_coefficients_mm"]
    return height-local[:, 2]+np.interp(xy[:, 0], *np.array(row["section_mm"]).T)


def review_section(triangles, row, fit):
    """Cut STL facets on the drawing plane. Bound error between knots too."""
    tri = (triangles-row["center_mm"]) @ section_frame(row, fit).T
    knots = np.array(row["section_mm"])[:, 0]
    spans = []
    for face in tri:
        # The half-open crossing rule counts edges lying on the cut once.
        a, b = face, np.roll(face, 1, axis=0)
        edges = (a[:, 1] > 0) != (b[:, 1] > 0)
        if not edges.any():
            continue
        a, b = a[edges], b[edges]
        p = a+(b-a)*(a[:, 1:2]/(a[:, 1:2]-b[:, 1:2]))
        left, right = p[np.argsort(p[:, 0])]
        lo, hi = max(left[0], knots[0]), min(right[0], knots[-1])
        if hi <= lo:
            continue
        # On each span, STL height minus design height is a quadratic.
        breaks = np.r_[lo, knots[(knots > lo) & (knots < hi)], hi]
        x = np.r_[breaks, .5*(breaks[1:]+breaks[:-1])]
        z = np.interp(x, [left[0], right[0]], [left[2], right[2]])
        diff = z-design_height(np.column_stack([x, np.zeros_like(x)]), row, fit)
        d, mid = np.split(diff, [len(breaks)])
        qa = 2*(d[:-1]+d[1:]-2*mid)
        qb = np.diff(d)-qa
        t = np.clip(np.divide(-qb, 2*qa, out=np.zeros_like(qb), where=qa != 0), 0, 1)
        peak = float(max(np.max(abs(d)), np.max(abs(d[:-1]+t*(qb+t*qa)))))
        spans.append((lo, hi, peak))
    end = knots[0]
    for lo, hi, _ in sorted(spans):
        if abs(lo-end) > 1e-6:
            return dict(covered=False)
        end = hi
    if end < knots[-1]-1e-6 or not spans:
        return dict(covered=False)
    return dict(covered=True, max_error_mm=max(s[2] for s in spans))
