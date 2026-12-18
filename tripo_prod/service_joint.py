"""Removable side lugs for a drafted console. CAD checks in mm, no load qualification."""

import math

import cadquery as cq

from .shop_review import _cut, radial_stack


SCREW = "NBK SSH-M3-8"
SOURCE = "https://www.nbk1560.com/en/products/specialscrew/nedzicom/miniaturescrew/SSH/SSH-M3/SSH-M3-8/"
SHANK, HEAD, HEIGHT, LENGTH = 1.5, 3., 1.3, 8.
BORE, COUNTER, DEPTH = 1.9, 3.5, 1.55


def fit_margins(thickness, offset):
    """Trial tolerance budget only. Offset includes registration and hole position."""
    shank = radial_stack(2*BORE, 2*SHANK, .05, 0., offset, 0.)
    cap = radial_stack(2*COUNTER, 2*HEAD, .05, .10, offset, 0.)
    if not math.isfinite(thickness) or thickness <= 0:
        raise ValueError("Invalid panel thickness")
    floor = thickness - DEPTH
    margins = dict(shank_radial_mm=shank["min_radial_mm"], head_radial_mm=cap["min_radial_mm"],
                   bearing_width_mm=HEAD-.05-BORE-.025-offset, head_recess_mm=DEPTH-.05-HEIGHT-.10,
                   floor_mm=floor-.10-.05, penetration_mm=LENGTH-.20-floor-.10-.05)
    return dict(offset_mm=offset, positive=min(margins.values()) > 1e-8, **margins)


def _volume(shape):
    if not shape.isValid():
        raise ValueError("Invalid Boolean result")
    return sum(abs(b.Volume(1e-7)) for b in shape.Solids())


def _clear(moving, fixed):
    for part in fixed:
        if _volume(moving.intersect(part)) > 1e-6:
            raise ValueError("Motion envelope blocked")


def check_slide(blank, fixed, travel):
    """Sweep all leading faces of a planar blank. Allow boundary contact."""
    v = cq.Vector(*travel)
    if not math.isfinite(v.Length) or v.Length == 0 or not fixed or len(blank.Solids()) != 1:
        raise ValueError("Expected one translating solid, a finite stroke and stationary parts")
    _clear(blank, fixed)
    count = 0
    for face in blank.Faces():
        if face.geomType() != "PLANE":
            raise ValueError("Use a planar outer blank for translation checks")
        if face.normalAt().dot(v.normalized()) > 1e-10:
            sweep = cq.Solid.extrudeLinear(face.outerWire(), face.innerWires(), v)
            if len(sweep.Solids()) != 1 or not sweep.isValid():
                raise ValueError("Invalid sweep")
            _clear(sweep, fixed)
            count += 1
    if not count:
        raise ValueError("No leading faces")
    return count


def _cylinder(origin, axis, radius, start, end):
    return cq.Solid.makeCylinder(radius, end-start, cq.Vector(*origin)+cq.Vector(*axis)*start, axis)


def seat(panel, origin, axis, thickness):
    """Check support through the whole annulus, not just contact at one edge."""
    def support(r):
        return _cylinder(origin, axis, r, DEPTH, thickness)
    annulus = _cut(support(HEAD), support(BORE))
    if _volume(_cut(annulus, panel)) > 1e-6:
        raise ValueError("Incomplete head bearing")
    return math.pi*(HEAD**2-BORE**2)


def lug_blank(draft):
    profile = [(-14, 0), (-2.8, 0), (-2.8, 2.8), (-draft*2.8, 2.8), (-draft*15, 15), (-14, 15)]
    return cq.Workplane("XZ", origin=(0, 8, 0)).polyline(profile).close().extrude(16).val()


def layout(p):
    cfg = p["construction"]
    d, h, w = p["side_draft"], cfg["base_mm"], p["width_mm"]/2
    t = cfg["wall_mm"]
    x = w - t - d*h
    y = math.floor(p["depth_mm"]/2 - 18.5)
    if (not 0 < d < .05 or y < 10 or x-15 <= .68*w
            or not 0 < cfg["lap_height_mm"] <= 2.4
            or not 0 < cfg["lap_width_mm"] + cfg["lap_clearance_mm"] <= 2.4
            or not 2.5 <= min(h,t) <= max(h,t) <= 4.):
        raise ValueError("Outside supported lug, lip or reserved cavity dimensions")
    return [dict(sign=s, x=s*x, y=q*y, z=h) for s in (1, -1) for q in (1, -1)]


def _place(body, mount):
    if mount["sign"] < 0:
        body = body.rotate((0, 0, 0), (0, 0, 1), 180)
    return body.translate((mount["x"], mount["y"], mount["z"]))


def lug_stages(p):
    """Independent construction from squared stock for the shared lug in position 1."""
    d = p["side_draft"]
    stock = cq.Solid.makeBox(14, 16, 15, (-14, -8, 0))
    wedge = (cq.Workplane("XZ", origin=(0, 9, 0))
             .polyline([(d,-1), (1,-1), (1,16), (-16*d,16)]).close().extrude(18).val())
    cuts = dict(step=cq.Solid.makeBox(4, 18, 3.8, (-2.8,-9,-1)), draft=wedge,
                bottom_thread_envelope=cq.Solid.makeCylinder(SHANK, 17, (-9,-3,-1)),
                side_thread_envelope=_cylinder((-10*d,3,10), cq.Vector(-1,0,-d).normalized().toTuple(),
                                               SHANK, -1, 16))
    m = layout(p)[0]
    return _place(stock, m), {key:_place(tool, m) for key,tool in cuts.items()}


def screw(origin, axis):
    """Nominal major-diameter shank and 1.5 AF hex recess. Threads not modeled."""
    head = _cylinder(origin, axis, HEAD, DEPTH-HEIGHT, DEPTH)
    rod = _cylinder(origin, axis, SHANK, DEPTH, DEPTH+LENGTH)
    face = cq.Vector(*origin) + cq.Vector(*axis)*(DEPTH-HEIGHT-.1)
    socket = cq.Workplane(cq.Plane(face, normal=axis)).polygon(6, 1.5, circumscribed=True).extrude(2.1)
    return _cut(head.fuse(rod), socket.val())


def add_joint(p, parts, stages):
    """Add secondary operations to the two unchanged straight-pull blanks."""
    d, cfg = p["side_draft"], p["construction"]
    stages["base"] = (parts["base"], {})
    hardware, joints = {}, {}
    blank = lug_blank(d)
    for i, m in enumerate(layout(p), 1):
        s, x, y, z = m["sign"], m["x"], m["y"], m["z"]
        lug = _place(blank, m)
        normal = cq.Vector(-s, 0, -d).normalized()
        side = cq.Vector(x-s*d*10, y+3*s, z+10)
        bottom = cq.Vector(x-s*9, y-3*s, 0)
        for role, panel, axis, origin, thickness in (
            ("side", "upper", normal, side, cfg["wall_mm"]/math.hypot(1, d)),
            ("bottom", "base", cq.Vector(0, 0, 1), bottom, z),
        ):
            name = f"{role}_{i}"
            if role == "side":
                origin -= axis*thickness
            a, o = axis.toTuple(), origin.toTuple()
            hole = _cylinder(o, a, BORE, -1, thickness+1)
            counter = _cylinder(o, a, COUNTER, -1, DEPTH)
            stages[panel][1].update({name+"_hole": hole, name+"_counter": counter})
            parts[panel] = _cut(_cut(parts[panel], hole), counter)
            lug = _cut(lug, _cylinder(o, a, SHANK, thickness-1, thickness+18))
            hardware[name] = screw(o, a)
            joints[name] = dict(panel=panel, lug=f"lug_{i}", origin_mm=o, axis=a,
                                thickness_mm=thickness, penetration_mm=LENGTH+DEPTH-thickness)
        hardware[f"lug_{i}"] = lug
    return hardware, joints


def check_service(p, members, joints, base_blank):
    """Check reverse assembly order using the STEP solids and conservative outer blanks."""
    cfg = p["construction"]
    if set(joints) != {f"{key}_{i}" for key in ("side", "bottom") for i in range(1, 5)}:
        raise ValueError("Expected eight fastener sites")
    rows = {}
    for name, site in joints.items():
        o, a, t = site["origin_mm"], site["axis"], site["thickness_mm"]
        area = seat(members[site["panel"]], o, a, t)
        # Check a complete ring of parent material around each nominal tapped length.
        def length_gauge(r):
            return _cylinder(o, a, r, t, DEPTH+LENGTH)
        ring = _cut(length_gauge(SHANK+1.25), length_gauge(SHANK))
        if _volume(_cut(ring, members[site["lug"]])) > 1e-6:
            raise ValueError(f"{name}: unsupported thread envelope")
        fixed = [body for key, body in members.items() if key != name]
        # Swept cylinders cover every screw position during a straight 20 mm withdrawal.
        _clear(_cylinder(o, a, HEAD, DEPTH-HEIGHT-20, DEPTH), fixed)
        _clear(_cylinder(o, a, SHANK, DEPTH-20, DEPTH+LENGTH), fixed)
        _clear(_cylinder(o, a, 2.5, -60, DEPTH-HEIGHT), fixed)
        probe = cq.Plane(cq.Vector(*o)-cq.Vector(*a), normal=a)
        bit = cq.Workplane(probe).polygon(6, 1.46, circumscribed=True).extrude(1+DEPTH-HEIGHT+1.8)
        _clear(bit.val(), [members[name]])
        rows[name] = dict(bearing_area_mm2=area, trial=fit_margins(t, .20), adverse=fit_margins(t, .40))
        if not rows[name]["trial"]["positive"]:
            raise ValueError(f"{name}: out of trial fit budget")

    # With four bottom screws out, the full uncut base bounds the perforated part.
    stationary = [s for k, s in members.items() if k != "base" and not k.startswith("bottom_")]
    if _volume(_cut(members["base"], base_blank)) > 1e-5:
        raise ValueError("Base not contained in checked blank")
    faces = check_slide(base_blank, stationary, (0, 0, -25))
    size = (p["width_mm"]*.68, p["depth_mm"]*.56, p["panel_z_mm"]*.50)
    reserved = cq.Solid.makeBox(*size, (-size[0]/2, -size[1]/2, cfg["base_mm"]+cfg["lap_height_mm"]+2))
    cavity_gap = min(reserved.distance(part) for part in members.values())
    _clear(reserved, list(members.values()))
    if cavity_gap < .5:
        raise ValueError("Reserved space lost")

    # With the base removed, release one side screw then move its lug in and down.
    for i, m in enumerate(layout(p), 1):
        fixed = [s for k, s in members.items() if k not in ("base", f"side_{i}", f"lug_{i}")
                 and not k.startswith("bottom_")] + [reserved]
        blank = _place(lug_blank(p["side_draft"]), m)
        if _volume(_cut(members[f"lug_{i}"], blank)) > 1e-5:
            raise ValueError("Lug not contained in checked blank")
        shift = (-m["sign"], 0, 0)
        check_slide(blank, fixed, shift)
        check_slide(blank.translate(shift), fixed, (0, 0, -25))
    return dict(fasteners=rows, screw_travel_mm=20, driver_diameter_mm=5, driver_reach_mm=60,
                bit_across_flats_mm=1.46, bit_seated_mm=1.8, lower_stroke_mm=25,
                base_leading_faces=faces, lug_inward_mm=1, lug_down_mm=25,
                reserved_box_mm=size, reserved_clearance_mm=cavity_gap,
                limits="Rigid nominal envelopes only. No torque, thread fit, driver handle or wiring check.")
