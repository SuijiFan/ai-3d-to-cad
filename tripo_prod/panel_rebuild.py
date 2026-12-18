"""Fit a tapered, two-plane console with three round controls to a raw Tripo mesh.

All fitting and CAD coordinates are in mm. The original artwork establishes the
semantic family. Only measured mesh data sets the housing and dial dimensions.
"""

import math
from pathlib import Path

import numpy as np
import trimesh
from scipy import ndimage
from scipy.optimize import least_squares
from scipy.spatial import HalfspaceIntersection


def read_console(path: Path, width_mm=165.):
    source = trimesh.load_mesh(path, skip_materials=True, process=False)
    source.merge_vertices(merge_tex=True, merge_norm=True)
    if not source.is_volume or width_mm <= 0:
        raise ValueError("Expected a closed mesh and a positive target width")
    # Tripo front +Z, right +X, up +Y. Put the bottom on XY with front -Y.
    scale = width_mm / source.extents[0]
    transform = np.eye(4)
    transform[:3, :3] = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])*scale
    transform[:3, 3] = -transform[:3, :3] @ [
        source.bounds[:, 0].mean(), source.bounds[0, 1], source.bounds[:, 2].mean()]
    source.apply_transform(transform)
    return source, transform


def _line(x, z):
    if len(x) < 50 or np.ptp(x) < 1:
        raise ValueError("Insufficient planar samples")
    keep = np.ones(len(x), dtype=bool)
    for _ in range(4):
        slope, intercept = np.polyfit(x[keep], z[keep], 1)
        err = np.abs(z - slope*x - intercept)
        keep = err < max(.03, 4*np.median(err))
    return float(slope), float(intercept), round(float(np.median(err)), 5)


def _control(xy, h):
    """Fit a cylinder on the panel normal and quantify the raw non-coaxiality."""
    center = np.mean(xy, axis=0)
    dist = np.linalg.norm(xy-center, axis=1)
    radius = np.quantile(dist, .85)
    cap = dist < .45*radius
    if cap.sum() < 30:
        raise ValueError("Cannot identify a flat control top")
    height = float(np.median(h[cap]))

    def circle(a, b):
        wall = xy[(h >= a*height) & (h <= b*height)]
        if len(wall) < 50:
            raise ValueError("Incomplete dial wall")
        return least_squares(lambda p: np.linalg.norm(wall-p[:2], axis=1)-p[2],
                             [*center, radius], loss="soft_l1", f_scale=.15)

    match = circle(.20, .80)
    low, high = circle(.21, .32), circle(.68, .79)
    cx, cy, r = match.x
    if r <= 3 or height < 3 or np.median(abs(match.fun)) > .07*r:
        raise ValueError("Projection is not a round control")
    # A 45 degree top chamfer is the radial + axial support deficit.
    rel = xy-[cx, cy]
    dr = np.linalg.norm(rel, axis=1)
    bands = np.floor((np.arctan2(rel[:, 1], rel[:, 0])+np.pi)*12/np.pi).astype(int)
    depths = [r+height-np.quantile((dr+h)[bands==i], .99) for i in range(24) if np.any(bands==i)]
    return dict(x_mm=round(float(cx), 3), u_mm=round(float(cy), 3), radius_mm=round(float(r), 3),
                height_mm=round(height, 3), bevel_mm=round(float(np.clip(np.median(depths), .25, .14*r)), 3),
                wall_mad_mm=round(float(np.median(abs(match.fun))), 4),
                raw_axis_drift_mm=round(float(np.linalg.norm(low.x[:2]-high.x[:2])), 4))


def fit(vertices):
    xyz = np.asarray(vertices, dtype=float)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or len(xyz)<500 or not np.isfinite(xyz).all():
        raise ValueError("Expected dense finite XYZ samples of an upright console")
    x, y, z = xyz.T
    w, d = np.ptp(x)/2, np.ptp(y)/2
    roof = ((abs(x)>.8*w) & (abs(x)<.9*w) & (abs(y)<.58*d) & (z>.35*z.max()))
    slope, top, top_err = _line(y[roof], z[roof])
    rear = (abs(x)<.7*w) & (y>.74*d) & (y<.90*d) & (z>top)
    back, level, back_err = _line(y[rear], z[rear])
    if (max(top_err, back_err) > .01*d or not abs(back) < slope
            or not .45*d < (level-top)/(slope-back) < .92*d):
        raise ValueError("Unresolved console roof break")
    # Fit left/right in one mirrored regression, retain separate front/back drafts.
    band = (z>.08*top) & (z<.6*top)
    sides = band & (abs(x)>.92*w) & (abs(y)<.7*d)
    dx = -_line(z[sides], abs(x[sides]))[0]
    drafts = []
    for k in (-1, 1):
        end = band & (k*y>.9*d) & (abs(x)<.7*w)
        drafts.append(-_line(z[end], k*y[end])[0])
    c = 1/math.hypot(1, slope)
    h = (z-top-slope*y)*c
    u = (y+slope*(z-top))*c
    side_gap = w-abs(x)-dx*z
    end_gap = d-abs(y)-np.where(y<0, drafts[0], drafts[1])*z
    corners = band & (side_gap>.25) & (side_gap<3) & (end_gap>.25) & (end_gap<3)
    chamfer = (abs(y)<d*.5) & (side_gap>.25) & (side_gap<3) & (h<-.25) & (h>-3)
    if min(corners.sum(), chamfer.sum()) < 20:
        raise ValueError("No measurable edge breaks")
    vertical = float(np.median((side_gap+end_gap)[corners]))
    rim = float(np.median((side_gap-h)[chamfer]))

    keep = h>max(1.3, .008*2*w)
    if keep.sum() < 240:
        raise ValueError("Expected three raised controls, too few samples above the panel")
    xy = np.c_[x[keep], u[keep]]
    grid = np.floor((xy-xy.min(axis=0))/(2*w/280)).astype(int)
    occ = np.zeros(grid.max(axis=0)+1, bool)
    occ[tuple(grid.T)] = True
    labels, count = ndimage.label(ndimage.binary_dilation(occ))
    ids = labels[tuple(grid.T)]
    islands = [ids==i for i in range(1, count+1) if (ids==i).sum()>.02*len(ids)]
    if len(islands) != 3:
        raise ValueError(f"Expected three raised controls, measured {len(islands)}")
    knobs = sorted([_control(xy[p], h[keep][p]) for p in islands], key=lambda k:k["x_mm"])
    return dict(width_mm=round(float(w*2), 4), depth_mm=round(float(d*2), 4),
                panel_slope=round(slope, 7), panel_z_mm=round(top, 4),
                rear_slope=round(back, 7), rear_z_mm=round(level, 4),
                side_draft=round(dx, 7), front_draft=round(drafts[0], 7), rear_draft=round(drafts[1], 7),
                corner_mm=round(vertical, 3), rim_mm=round(rim, 3),
                controls=dict(zip(("knob_left", "knob_mid", "knob_main"), knobs)),
                panel_mad_mm=top_err, rear_mad_mm=back_err,
                construction=dict(wall_mm=3.2, base_mm=3.2, lap_height_mm=2.0, lap_clearance_mm=.4,
                                  lap_width_mm=1.6, stem_radius_mm=3.2, stem_clearance_mm=.4,
                                  under_knob_mm=.4, recess_depth_mm=.45, radial_margin_mm=.55))


def _polyhedron(planes, inside):
    """Intersect measured halfspaces, making one analytic B-Rep face per active plane."""
    import cadquery as cq
    cuts = np.array(planes)
    raw = HalfspaceIntersection(cuts, np.asarray(inside, dtype=float)).intersections
    vertices = np.unique(np.round(raw, 8), axis=0)
    faces = []
    for a,b,c,k in cuts:
        normal = np.array([a,b,c])
        ring = vertices[abs(vertices@normal+k)<1e-6]
        if len(ring)<3:
            continue
        offset = ring-ring.mean(axis=0)
        axis = offset[0]/np.linalg.norm(offset[0])
        angle = np.arctan2(offset@np.cross(normal,axis), offset@axis)
        edges = cq.Wire.makePolygon(ring[np.argsort(angle)].tolist(), close=True)
        faces.append(cq.Face.makeFromWires(edges))
    solid = cq.Solid.makeSolid(cq.Shell.makeShell(faces))
    if not solid.isValid() or solid.Volume() <= 0:
        raise ValueError("Ill-conditioned plane intersections")
    return solid


def _hull(p, bottom, *, inset=0., cap=None, outer=False, mirror_z=None):
    sides = np.array([[1., 0, p["side_draft"], -p["width_mm"]/2],
                      [-1., 0, p["side_draft"], -p["width_mm"]/2]])
    ends = np.array([[0., -1, p["front_draft"], -p["depth_mm"]/2],
                     [0., 1, p["rear_draft"], -p["depth_mm"]/2]])
    walls = [*sides, *ends]
    if mirror_z is not None:
        # Open the inside of the lip toward the core, keeping the root contour.
        for plane in walls:
            plane[3] += 2 * mirror_z * plane[2]
            plane[2] *= -1
    roof = ([np.array([0., 0, 1, -cap])] if cap is not None else
            [np.array([0., -p[k+"_slope"], 1, -p[k+"_z_mm"]]) for k in ("panel","rear")])
    roof = [a / np.linalg.norm(a[:3]) for a in roof]
    floor = np.array([0., 0, -1, bottom])
    cuts = [floor]
    up = np.array([0, 0, 0, 1])
    cuts += [a+inset*up for a in walls+roof]
    cuts += [a+b+(p["corner_mm"]+inset*math.sqrt(2))*up for a in sides for b in ends]
    if outer:
        bevel = p["rim_mm"] if cap is None else .25
        cuts += [a+b+bevel*up for a in walls for b in roof]
        cuts += [a+floor+.25*up for a in walls]
    inside = [0., 0., (bottom+(cap if cap is not None else p["panel_z_mm"])-inset)/2]
    return _polyhedron(cuts, inside)


def _lathe(r, z0, z1, edge):
    import cadquery as cq
    return (cq.Workplane("XZ").polyline([(0,z0), (r-.25,z0), (r,z0+.25),
                                         (r,z1-edge), (r-edge,z1), (0,z1)])
            .close().revolve(360, (0,0), (0,1)).val())


def build(p):
    """User-editable assembly. Knob axes are normalized to the fitted panel normal."""
    parts, details, _ = build_stages(p)
    return parts, details


def build_stages(p, *, bonded_lap=False):
    """Keep the shell before angled panel cuts and the dials before blind D sockets."""
    import cadquery as cq
    if set(p["controls"]) != {"knob_left", "knob_mid", "knob_main"}:
        raise ValueError("Expected exactly three named controls")
    cfg = p["construction"]
    t, base_z = cfg["wall_mm"], cfg["base_mm"]
    lap = cfg["lap_height_mm"]
    if min(t,base_z)<2 or min(cfg.values())<=0 or cfg["recess_depth_mm"]>=t-1:
        raise ValueError("Insufficient wall or clearance specification")
    outer = _hull(p, base_z, outer=True)
    pocket = _hull(p, base_z-1, inset=t)
    upper = outer.cut(pocket)
    base = _hull(p, 0, cap=base_z, outer=True)
    gap = t + cfg["lap_clearance_mm"]
    # Raise the cap by the inset so that the two lip contours terminate at a common Z.
    lip = _hull(p,base_z-.1,inset=gap,cap=base_z+lap+gap)
    inner = gap+cfg["lap_width_mm"]
    lip = lip.cut(_hull(p,base_z-.2,inset=inner,cap=base_z+lap+1+inner,
                        mirror_z=base_z if bonded_lap else None))
    details = dict(empty_shell_mm3=outer.Volume()-upper.Volume(), bosses=[], controls={})

    def cyl(radius, a, b, x=0, y=0):
        return cq.Solid.makeCylinder(radius,b-a,(x,y,a))

    for sign in (() if bonded_lap else (-1,1)):
        for side in (-1,1):
            x = sign*(p["width_mm"]/2-t-3.5)
            y = side*(p["depth_mm"]/2-t-8)
            upper = upper.fuse(cyl(4.7,base_z,base_z+13,x,y))
            upper = upper.cut(cyl(1.3,base_z-1,base_z+10,x,y))
            lip = lip.cut(cyl(5.3,base_z-1,base_z+lap+1,x,y))
            base = base.cut(cyl(1.75,-1,base_z+1,x,y)).cut(cyl(3.2,-1,1.35,x,y))
            details["bosses"].append([x,y])
    parts = dict(base=base.fuse(lip).clean())
    stages = {"upper": (upper, {})}
    slope = p["panel_slope"]
    angle = math.degrees(math.atan(slope))
    c = 1/math.hypot(1,slope)
    for name, knob in p["controls"].items():
        x,y,r = knob["x_mm"],knob["u_mm"],knob["radius_mm"]
        center = (x,y*c,p["panel_z_mm"]+y*slope*c)
        reach = r+cfg["radial_margin_mm"]
        ridge = (p["rear_z_mm"]-p["panel_z_mm"])/(slope-p["rear_slope"])
        if (abs(x)+reach > p["width_mm"]/2-t or (y+reach)*c >= ridge
                or (y-reach)*c < -p["depth_mm"]/2+t or r <= cfg["stem_radius_mm"]):
            raise ValueError(f"{name}: knob or recess outside the sloped panel")

        def place(shape):
            return shape.rotate((0,0,0),(1,0,0),angle).translate(center)
        stem = cfg["stem_radius_mm"]
        bore = place(cyl(stem+cfg["stem_clearance_mm"], -t-2, 1))
        seat = place(cyl(r+cfg["radial_margin_mm"], -cfg["recess_depth_mm"],1))
        stages["upper"][1].update({name+"_bore": bore, name+"_seat": seat})
        upper = upper.cut(bore).cut(seat)
        handle = _lathe(r,cfg["under_knob_mm"],knob["height_mm"],knob["bevel_mm"])
        handle = handle.fuse(cyl(stem,-t-2,1))
        socket = cyl(2,-t-3,2.5).intersect(cq.Solid.makeBox(5,6,t+7,(-3.4,-3,-t-3)))
        stages[name] = (place(handle), {"D_socket": place(socket)})
        parts[name] = place(handle.cut(socket).clean())
        details["controls"][name] = dict(center_mm=center, normal=[0,-slope*c,c])
    parts["upper"] = upper.clean()
    return parts, details, stages


def export(parts, out):
    import cadquery as cq
    target=out/"parts"
    target.mkdir(parents=True,exist_ok=True)
    assembly=cq.Assembly(name="DAC")
    for key, item in parts.items():
        if not item.isValid() or len(item.Solids())!=1:
            raise ValueError(f"Invalid CAD solid: {key}")
        if not item.exportStl(str(target/f"{key}.stl"), tolerance=.01, angularTolerance=.045,relative=False):
            raise ValueError(f"Failed to mesh: {key}")
        assembly.add(item,name=key)
    assembly.export(str(out/"assembly.step"))

def deviation(raw, meshes, p, samples=60000):
    """Area-weighted raw exterior to nearest rebuilt triangle, in the common frame."""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

    rebuilt = trimesh.util.concatenate(list(meshes.values()))
    poly = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.ascontiguousarray(rebuilt.vertices), deep=True))
    poly.SetPoints(pts)
    cells = vtk.vtkCellArray()
    cells.SetData(3, numpy_to_vtkIdTypeArray(np.asarray(rebuilt.faces, dtype=np.int64).ravel(), deep=True))
    poly.SetPolys(cells)
    locator = vtk.vtkStaticCellLocator()
    locator.SetDataSet(poly)
    locator.BuildLocator()
    data, _ = trimesh.sample.sample_surface(raw, samples, seed=42)
    closest, cell, sub, d2 = [0.]*3, vtk.reference(0), vtk.reference(0), vtk.reference(0.)
    err = np.empty(samples)
    for i, point in enumerate(data):
        locator.FindClosestPoint(point, closest, cell, sub, d2)
        err[i] = math.sqrt(float(d2))

    def stats(mask):
        values = err[mask]
        if not len(values):
            raise ValueError("Unobserved surface class")
        return dict(samples=len(values), median_mm=float(np.median(values)),
                    p95_mm=float(np.quantile(values,.95)), p99_mm=float(np.quantile(values,.99)),
                    max_mm=float(values.max()), over_1mm_pct=float(np.mean(values>1)*100))

    x,y,z = data.T
    angle = math.atan(p["panel_slope"])
    h = (z-p["panel_z_mm"])*math.cos(angle)-y*math.sin(angle)
    u = y*math.cos(angle)+(z-p["panel_z_mm"])*math.sin(angle)
    groups = {k:stats((h>1.3) & (np.hypot(x-knob["x_mm"], u-knob["u_mm"]) < knob["radius_mm"]+1.5))
              for k,knob in p["controls"].items()}
    worst = int(err.argmax())
    return dict(method="One-sided, area weighted. Original exterior to closest exported assembly triangle.",
                seed=42, all_surface=stats(np.ones(samples,bool)), housing=stats(h<=1.3), dials=groups,
                worst_source_point_mm=data[worst].tolist(), original_extents_mm=raw.extents.tolist(),
                assembled_extents_mm=rebuilt.extents.tolist(),
                size_delta_mm=(rebuilt.extents-raw.extents).tolist())


def inspect_exports(out, parts, p, details):
    """Read every CAD body and every STL back, then check the assembled interfaces."""
    from itertools import combinations
    from collections import Counter
    import cadquery as cq

    read = cq.importers.importStep(str(out/"assembly.step")).solids().vals()
    if len(read) != len(parts):
        raise ValueError("STEP solid count changed")
    solids, meshes, rows = {}, {}, {}
    types = Counter()
    for key, shape in parts.items():
        item = min(read, key=lambda body:(body.Center()-shape.Center()).Length)
        read.remove(item)
        solids[key] = item
        mesh = meshes[key] = trimesh.load_mesh(out/"parts"/(key+".stl"))
        volume_error = abs(item.Volume()-shape.Volume())
        if (not item.isValid() or volume_error > 1e-4 or (item.Center()-shape.Center()).Length > .0001
                or not mesh.is_volume or mesh.body_count != 1
                or abs(mesh.volume/item.Volume()-1) > .001):
            raise ValueError(f"Round trip failed: {key}")
        types.update(surface.geomType() for surface in item.Faces())
        rows[key] = dict(valid=True, watertight=True, step_faces=len(item.Faces()),
                         step_volume_mm3=item.Volume(), step_volume_error_mm3=volume_error,
                         stl_triangles=len(mesh.faces), stl_volume_mm3=float(mesh.volume))
    if set(types)-{"PLANE","CYLINDER","CONE"}:
        raise ValueError("Unexpected freeform surface in the analytic assembly")

    checks = []
    for a,b in combinations(solids, 2):
        gap = solids[a].distance(solids[b])
        overlap = solids[a].intersect(solids[b]).Volume()
        if abs(overlap)>1e-5 or (set((a,b))!={"base","upper"} and gap<.1):
            raise ValueError(f"Pair interference: {a} / {b}")
        checks.append(dict(parts=[a,b], gap_mm=gap, overlap_mm3=overlap))

    cfg = p["construction"]
    body, base = solids["upper"],solids["base"]
    # A continuous rotation about the common axis remains inside the two
    # coaxial cylinders, including the D socket and handle bevels.
    rotations = {}
    for key, dat in details["controls"].items():
        center, axis = np.array(dat["center_mm"]), np.array(dat["normal"])
        def gauge(radius, lo, hi):
            return cq.Solid.makeCylinder(radius, hi-lo, tuple(center+lo*axis), tuple(axis))
        r, h = p["controls"][key]["radius_mm"], p["controls"][key]["height_mm"]
        start = -cfg["wall_mm"]-2
        handle = gauge(r, cfg["under_knob_mm"], h)
        stem = gauge(cfg["stem_radius_mm"], start, 1)
        bound = handle.fuse(stem)
        uncovered = solids[key].cut(bound).Volume()
        gap = min(bound.distance(other) for k,other in solids.items() if k!=key)
        test = gauge(1.4, start-1, 2.2)
        socket_gap = solids[key].distance(test)
        if gap<.15 or abs(uncovered)>1e-5 or socket_gap<.1:
            raise ValueError(f"Dial movement or D socket check failed: {key}")
        rotations[key] = dict(angle_deg=360, clearance_lower_bound_mm=gap,
                              outside_envelope_mm3=uncovered, socket_gauge_gap_mm=socket_gap)

    paths = []
    for x,y in details["bosses"]:
        probe = cq.Solid.makeCylinder(1.2, cfg["base_mm"]+10.8, (x,y,-1))
        gap = min(probe.distance(body),probe.distance(base))
        if gap<.09:
            raise ValueError("Clearance hole and pilot are misaligned")
        paths.append(dict(xy_mm=[x,y], pilot_gauge_gap_mm=gap))
    pull = [base.translate((0,0,-step)).distance(body) for step in np.arange(.25,cfg["lap_height_mm"]+1,.25)]
    if min(pull)<.1:
        raise ValueError("Base extraction blocked")
    free = [p["width_mm"]*.68, p["depth_mm"]*.56, p["panel_z_mm"]*.50]
    pos = (-free[0]/2, -free[1]/2, cfg["base_mm"]+cfg["lap_height_mm"]+2)
    block = cq.Solid.makeBox(*free,pos)
    gap = min(block.distance(shape) for shape in solids.values())
    if gap<.5:
        raise ValueError("Interior service volume obstructed")
    return meshes, dict(parts=rows, analytic_faces=dict(types), paired_interference=checks,
                        base_clearance_samples_mm=pull, base_pull_increment_mm=.25,
                        cavity_box_mm=free, cavity_box_min_mm=pos, cavity_min_gap_mm=gap,
                        boss_paths=paths, dial_checks=rotations)
