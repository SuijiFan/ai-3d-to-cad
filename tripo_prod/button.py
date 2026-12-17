"""A captive push button extracted from a +Z-facing shell, in millimetres."""

import math

import manifold3d as m3d


_SIDES = 64
_EPS = 1e-6


def _volume(solid):
    v = solid.volume()
    if solid.status() != m3d.Error.NoError or not math.isfinite(v) or v < -_EPS:
        raise ValueError(f"Button Boolean failed: {solid.status()}")
    return max(0.0, v)


def _check_part(solid):
    # Ignore sub-resolution numerical fragments in the count, preserving the
    # input geometry rather than replacing it with only the largest shell.
    if _volume(solid) <= _EPS or sum(p.volume() > 1e-5 for p in solid.decompose()) != 1:
        raise ValueError("Button and housing must each be one connected body")


def add_button(parts: dict[str, m3d.Manifold], spec: dict) -> dict:
    """Retain the original top surface, add an inward stem and stop lip.

    The inside face is flat at inner_z_mm. The nominal pose has axial_gap_mm
    of free play before the lip seats. There is no spring or switch model.
    """
    part, name = spec["part"], spec["name"]
    if part not in parts or not name or name in parts:
        raise ValueError("Select an existing housing and an unused button name")
    shell = parts[part]
    _check_part(shell)
    x, y = map(float, spec["center_mm"])
    z, r, c, lip_r, lip_h, gap, travel = (float(spec[k]) for k in (
        "inner_z_mm", "radius_mm", "clearance_mm", "lip_radius_mm",
        "lip_height_mm", "axial_gap_mm", "travel_mm"
    ))
    if not all(map(math.isfinite, (x, y, z, r, c, lip_r, lip_h, gap, travel))) or min(
        r, c, lip_r, lip_h, gap, travel
    ) <= _EPS:
        raise ValueError("Expected finite coordinates and positive button dimensions")
    cosine = math.cos(math.pi / _SIDES)
    bore = r + c / cosine
    if lip_r * cosine <= bore + _EPS:
        raise ValueError("The retaining lip must extend past the entire bore")

    def cylinder(radius, bottom, top):
        return m3d.Manifold.cylinder(top - bottom, radius, radius, _SIDES).translate([x, y, bottom])

    bottom, top = shell.bounding_box()[2], shell.bounding_box()[5]
    if not bottom <= z < top:
        raise ValueError("Inner face lies outside the housing")
    lip_top = z - gap
    lip_bottom = lip_top - lip_h
    # Check the full bearing disk, not just a centre ray. The stem needs
    # continuous guidance even at the bottom of the specified stroke.
    if (_volume(cylinder(lip_r, z, z + c) - shell) > _EPS
            or _volume(cylinder(r, z, z + travel) - shell) > _EPS
            or _volume(cylinder(lip_r, lip_bottom - travel, z) ^ shell) > _EPS):
        raise ValueError("No uninterrupted seat or insufficient stroke at the inner wall")

    cap = shell ^ cylinder(r, z, top + c)
    housing = shell - cylinder(bore, z - c, top + c)
    stem = cylinder(r, lip_top - lip_h / 2, z + c / 2)
    key = cap + stem + cylinder(lip_r, lip_bottom, lip_top)
    _check_part(key)
    _check_part(housing)
    tip = key.bounding_box()[5]

    # The two cylinders contain every intermediate pose, including release
    # to the stop. This catches obstacles that miss both endpoints.
    def sweep(distance):
        return (cylinder(r, lip_top - distance, tip + gap)
                + cylinder(lip_r, lip_bottom - distance, z))

    pressed = sweep(travel)
    obstacles = [housing, *(p for k, p in parts.items() if k != part)]
    interference = max(_volume(pressed ^ other) for other in obstacles)
    radial = cylinder(r, z, tip).min_gap(housing, 2 * c)
    if interference > _EPS or radial < c - _EPS:
        raise ValueError("Button motion is blocked or the bore lacks radial clearance")
    # Beyond the release limit the lip must engage the inner seat.
    overrun = min(c, lip_h) / 2
    contact = _volume(key.translate([0, 0, gap + overrun]) ^ housing)
    if contact <= _EPS:
        raise ValueError("No positive retaining stop at the release limit")

    withdrawal = tip - bottom + c
    removal = sweep(withdrawal)
    if _volume(removal ^ housing) > _EPS:
        raise ValueError("Button cannot be withdrawn inward through the open housing")
    remove_first = [k for k, p in parts.items() if k != part and _volume(removal ^ p) > _EPS]
    overlap = _volume(key ^ housing)
    if overlap > _EPS:
        raise ValueError("Button intersects its housing")

    parts[part], parts[name] = housing, key
    return {
        "part": part, "name": name, "center_mm": [x, y], "radial_clearance_mm": radial,
        "axial_gap_mm": gap, "travel_mm": travel, "stop_area_mm2": contact / overrun,
        "press_verified": True, "retention_verified": True, "return_spring": False,
        "overlap_mm3": overlap, "swept_overlap_mm3": interference,
        "disassembly_verified": True, "withdrawal_axis": [0, 0, -1],
        "withdrawal_mm": withdrawal, "remove_first": remove_first,
    }


def verify_button(parts: dict[str, m3d.Manifold], spec: dict, keepouts: list[dict], removals: list[dict]) -> dict:
    """Independently verify a finished key against the final, reloaded STL solids."""
    tol = 0.0001  # mm, float32 STL coordinate tolerance
    name, part = spec["name"], spec["part"]
    if name not in parts or part not in parts:
        raise ValueError(f"Missing finished button or housing: {name}, {part}")
    key, shell = parts[name], parts[part]
    _check_part(key)
    _check_part(shell)
    x, y = spec["center_mm"]
    z, r, c = spec["inner_z_mm"], spec["radius_mm"], spec["clearance_mm"]
    lip_r, lip_h = spec["lip_radius_mm"], spec["lip_height_mm"]
    travel, gap = spec["travel_mm"], spec["axial_gap_mm"]
    lip_top, lip_bottom = z - gap, z - gap - lip_h
    tip = key.bounding_box()[5]
    if min(r, c, lip_h, travel, gap) <= 2 * tol or tip < z + travel - tol:
        raise ValueError(f"{name}: insufficient dimensions at STL precision")

    def cylinder(radius, bottom, top):
        return m3d.Manifold.cylinder(top - bottom, radius, radius, _SIDES).translate([x, y, bottom])

    def sweep(down, up):
        return (cylinder(r + tol, lip_top - down - tol, tip + up + tol)
                + cylinder(lip_r + tol, lip_bottom - down - tol, lip_top + up + tol))

    # The envelope must really bound the final key. Verify the lip's material
    # separately, since subtractive edits could leave its bounds unchanged.
    lip = cylinder(lip_r - tol, lip_bottom + tol, lip_top - tol)
    if _volume(key - sweep(0, 0)) > _EPS or _volume(lip - key) > _EPS:
        raise ValueError(f"{name}: altered button shape or missing retaining lip")
    radial = key.trim_by_plane([0, 0, 1], z).min_gap(shell, 2 * c)
    if radial < c - tol or _volume(key ^ shell) > _EPS:
        raise ValueError(f"{name}: inadequate assembled clearance")
    # At full release contact with the housing is intended. Allow only the
    # STL tolerance at that seat, without relaxing checks on other objects.
    if _volume(shell ^ sweep(travel, gap - 2 * tol)) > _EPS:
        raise ValueError(f"{name}: blocked press or release")
    # Contact at overrun alone can mask an oversized axial gap. The bearing
    # annulus must start at the intended release plane across the whole lip.
    bore = r + c / math.cos(math.pi / _SIDES)
    seat = cylinder(lip_r - tol, z + tol, z + c - tol) - cylinder(bore + tol, z, z + c)
    if _volume(seat) <= _EPS or _volume(seat - shell) > _EPS:
        raise ValueError(f"{name}: incomplete or recessed retaining seat")
    overrun = min(c, lip_h) / 2
    area = _volume(key.translate([0, 0, gap + overrun]) ^ shell) / overrun
    if area <= _EPS:
        raise ValueError(f"{name}: no retaining contact after release")
    pressed = sweep(travel, gap)
    others = {k: p for k, p in parts.items() if k not in (name, part)}
    for k, solid in others.items():
        if _volume(pressed ^ solid) > _EPS:
            raise ValueError(f"{name}: press or release collides with {k}")
    for box in keepouts:
        size = [b - a for a, b in zip(box["min_mm"], box["max_mm"])]
        reserved = m3d.Manifold.cube(size).translate(box["min_mm"])
        if _volume(pressed ^ reserved) > _EPS:
            raise ValueError(f"{name}: press or release enters keepout {box['name']}")

    # The first of the pair to move must take the key inward relative to
    # the shell. Check its continuous path regardless of the plan's step.
    for move in removals:
        moving = move["part"]
        if moving in (name, part):
            break
        others.pop(moving, None)
    else:
        raise ValueError(f"{name}: no removal of button or housing")
    dx, dy, dz = move["direction"]
    if dx or dy or (dz >= 0 if moving == name else dz <= 0):
        raise ValueError(f"{name}: remove the key along -Z or its housing along +Z")
    distance = move["distance_mm"]
    removal = sweep(distance, 0)
    if tip - distance >= shell.bounding_box()[2] or _volume(removal ^ shell) > _EPS:
        raise ValueError(f"{name}: removal does not clear the housing")
    if moving == name:
        for k, solid in others.items():
            if _volume(removal ^ solid) > _EPS:
                raise ValueError(f"{name}: remove {k} before withdrawing the button")
    return {
        "passed": True, "name": name, "part": part, "tolerance_mm": tol,
        "radial_clearance_mm": radial, "axial_gap_mm": gap, "stop_area_mm2": area, "travel_mm": travel,
        "press_verified": True, "retention_verified": True, "return_spring": False,
        "keepouts_checked": [k["name"] for k in keepouts], "disassembly_verified": True,
        "first_moved": moving, "relative_withdrawal_mm": distance,
    }
