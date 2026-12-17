"""Static screening on the installed front bow. Units are mm, N and MPa."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon
import trimesh

from tripo_prod.elasticity import quadratic, refine, refine_marked, solve, surface, von_mises


def _shape(bary):
    i, j = np.triu_indices(3, 1)
    return np.column_stack([bary*(2*bary-1), 4*bary[:, i]*bary[:, j]])


def cantilever():
    """Exact pure bending: traction proportional to z, nu=0, clamp at x=0."""
    from itertools import permutations
    length, width, height = 40., 4., 3.
    modulus, moment = 2000., 10.
    xyz = np.indices((2, 2, 2)).reshape(3, -1).T * [length, width, height] - [0, 0, height/2]
    tets = np.array([[0, i, i+j, 7] for i, j, k in permutations((1, 2, 4))])
    x, e = quadratic(xyz, tets)
    faces = surface(e)
    loads = np.zeros_like(x)
    inertia = width*height**3/12
    # Degree-three exact triangle rule for the linear traction times quadratic shape functions.
    bary = np.vstack([np.full(3, 1/3), .2+.4*np.eye(3)])
    weights = np.array([-27, 25, 25, 25])/48
    for f in faces[np.all(x[faces, 0] == length, axis=1)]:
        stress = -moment*(bary @ x[f[:3], 2])/inertia
        loads[f, 0] += width*height/2 * ((weights*stress) @ _shape(bary))
    u, _, s, _ = solve(x, e, x[:, 0] == 0, loads, modulus, 0)
    k = moment/(modulus*inertia)
    exact = np.column_stack([-k*x[:, 0]*x[:, 2], np.zeros(len(x)), k*x[:, 0]**2/2])
    error = np.max(np.abs(u-exact))
    if error > 1e-7 or np.max(np.abs(s[:, :, 1:])) > 1e-7:
        raise ValueError("Pure bending reference failed")
    return dict(beam_mm=[length, width, height], moment_n_mm=moment, young_mpa=modulus, poisson=0,
                exact_tip_mm=k*length**2/2, fe_tip_mm=float(u[:, 2].max()), max_error_mm=float(error))


def _pad_load(nodes, faces, cx):
    """Unit pressure on the actual pad clipped to the 9.2 mm effective seat."""
    centre = np.array([cx, -68.])
    disc = Point(centre).buffer(4.6, quad_segs=96)
    result = np.zeros(len(nodes))
    for f in faces:
        tri = nodes[f[:3], :2]
        if np.max(abs(tri.mean(axis=0)-centre)) > 7:
            continue
        piece = Polygon(tri).intersection(disc)
        if piece.area <= 1e-12:
            continue
        p = np.array(piece.exterior.coords)[:-1]
        # Triangulate the convex intersection as a fan, integrate each piece to degree 2.
        sub = np.stack((np.broadcast_to(p[0], p[1:-1].shape), p[1:-1], p[2:]), axis=1)
        area = np.abs(np.linalg.det(sub[:, 1:]-sub[:, :1])) / 2
        samples = ((1/6 + .5*np.eye(3)) @ sub).reshape(-1, 2)
        st = (samples-tri[0]) @ np.linalg.inv(tri[1:]-tri[0])
        bary = np.column_stack((1-st.sum(axis=1), st))
        result[f] += np.repeat(area/3, 3) @ _shape(bary)
    if result.sum() < 20:
        raise ValueError("Insufficient contact at z=-1.4. Verify installed bow coordinates.")
    return result


def boundaries(nodes, cells, force):
    if not 0 < force < np.inf:
        raise ValueError("Each hub needs a finite positive force")
    faces = surface(cells)
    fixed = np.zeros(len(nodes), dtype=bool)
    for y, radius in [(-19., 2.30), (-24.6, 1.45)]:
        radial = np.hypot(nodes[:, 1]-y, nodes[:, 2]-3.45)
        wall = faces[np.all(abs(radial[faces] - radius) < .003, axis=1)]
        if not len(wall) or np.ptp(nodes[wall, 0]) < 14:
            raise ValueError("Missing pivot or lock bore")
        fixed[wall] = True
    top = faces[np.all(abs(nodes[faces, 2]+1.4) < 1e-5, axis=1)]
    loads = np.zeros_like(nodes)
    pads = []
    for cx in [-49., 49.]:
        weights = _pad_load(nodes, top, cx)
        area = float(weights.sum())
        loads[:, 2] += force*weights/area
        pads.append(dict(area_mm2=area, centre_mm=(weights @ nodes / area).tolist(),
                         pressure_mpa=force/area))
    return fixed, loads, pads


def assess(x, e, force, modulus, nu, volume):
    fixed, loads, pads = boundaries(x, e, force)
    u, residual, sigma, vol = solve(x, e, fixed, loads, modulus, nu)
    reaction = np.where(fixed[:, None], residual, 0.)
    net = reaction+loads
    error = np.linalg.norm(net.sum(axis=0))
    torque = np.linalg.norm(np.cross(x, net).sum(axis=0))
    free = np.linalg.norm(residual[~fixed])
    if (not np.isclose(vol.sum(), volume, rtol=1e-6) or error > 1e-6*force
            or torque > 1e-4*force or free > 1e-6*force):
        raise ValueError("Volume, force, moment or free-DOF equilibrium check failed")
    vm = von_mises(sigma)
    order = np.argsort(vm.ravel())
    weight = np.cumsum(np.repeat(vol/4, 4)[order])
    p99 = vm.ravel()[order[np.searchsorted(weight, .99*weight[-1])]]
    disp = np.linalg.norm(u, axis=1)
    peak, gp = np.unravel_index(vm.argmax(), vm.shape)
    summary = dict(nodes=len(x), elements=len(e), volume_mm3=float(vol.sum()), pads=pads,
                   fixed_nodes=int(fixed.sum()), reaction_n=reaction.sum(axis=0).tolist(),
                   net_error_n=float(error), moment_error_n_mm=float(torque), free_error_n=float(free),
                   max_displacement_mm=float(disp.max()), max_position_mm=x[disp.argmax()].tolist(),
                   mean_pad_z_mm=float(np.sum(loads*u)/(2*force)), vm_p99_mpa=float(p99),
                   vm_max_mpa=float(vm[peak, gp]), peak_element=int(peak))
    arrays = dict(nodes_mm=x, cells=e, fixed=fixed, loads_n=loads, reaction_n=reaction,
                  displacement_mm=u, stress_mpa=sigma, von_mises_mpa=vm, volume_mm3=vol)
    return summary, arrays


def _mark(data, nu, fraction=.8):
    """Select the smallest set accounting for a given share of the strain energy."""
    s = data["stress_mpa"]
    norm2 = np.sum(s**2, axis=2) + np.sum(s[:, :, 3:]**2, axis=2)
    energy = data["volume_mm3"] * ((1+nu)*norm2 - nu*s[:, :, :3].sum(axis=2)**2).mean(axis=1)
    order = np.argsort(-energy)
    return order[:1+np.searchsorted(np.cumsum(energy[order]), fraction*energy.sum())]


def plot(report, data, target):
    """XY projection of field maxima through thickness, on undeformed geometry."""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.collections import PolyCollection
    from matplotlib.colors import LinearSegmentedColormap, Normalize
    from matplotlib.cm import ScalarMappable

    from matplotlib.font_manager import fontManager
    plt.rcParams["font.family"] = [f for f in ["DejaVu Sans", "Microsoft YaHei", "Noto Sans CJK SC"]
                                    if f in fontManager.get_font_names()]
    fine = report["levels"][-1]
    x, e = data["nodes_mm"], data["cells"]
    disp = np.linalg.norm(data["displacement_mm"], axis=1)[e].max(axis=1)
    vm = data["von_mises_mpa"].max(axis=1)
    face = x[e[:, [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]]], :2]
    fig = plt.figure(figsize=(14, 7), facecolor="#f7f8f7")
    ink = "#172f42"

    def label(x0, y, text, size, bold=False):
        fig.text(x0, y, text, fontsize=size, color=ink, weight="bold" if bold else "regular")

    label(.047, .89, "SKATE    前弧翼静载初筛", 24, True)
    label(.047, .82, f"双销孔内壁固支    /    两电机座各向上 {report['force_n_each']:g} N    /    "
          f"等效模量 {report['young_mpa']:g} MPa    /    泊松比 {report['poisson']:g}    /    "
          f"{fine['elements']:,} 个二次四面体", 12)
    fields = [(disp, disp.max(), "合位移", "mm", ["#cbe7ea", "#35aaad", "#196491", "#0d2552"]),
              (vm, fine["vm_p99_mpa"], "von Mises 等效应力", "MPa", ["#fae3b7", "#fba245", "#db552a", "#8d1832"])]
    for i, (values, limit, title, unit, colors) in enumerate(fields):
        left = .047 + i*.475
        label(left, .72, title, 15, True)
        label(left+.274, .72, f"峰值  {values.max():.3f} {unit}", 13)
        ax = fig.add_axes([left, .19, .427, .49], frameon=False)
        ax.set_aspect("equal")
        ax.set_axis_off()
        cmap = LinearSegmentedColormap.from_list("field", colors)
        norm = Normalize(0, limit, clip=True)
        order = np.argsort(values)
        polys = PolyCollection(face[order].reshape(-1, 3, 2), edgecolors="none", antialiased=False,
                               facecolors=np.repeat(cmap(norm(values[order])), 4, axis=0))
        ax.add_collection(polys)
        ax.set_xlim(-84, 84)
        ax.set_ylim(-107, -9)
        ax.scatter([-49, 49], [-68, -68], s=650, facecolors="none", edgecolors=ink, linewidth=.9,
                   linestyle="dashed")
        cb = fig.add_axes([left+.02, .16, .39, .016])
        bar = fig.colorbar(ScalarMappable(norm, cmap), cax=cb, orientation="horizontal",
                           ticks=np.linspace(0, limit, 5), format="%.2f", extend="max" if i else "neither")
        bar.outline.set_visible(False)
    label(.047, .045, "沿厚度取单元最大值，虚线圈为加载位置。应力色标上限取体积加权 P99，深红区域含更高值。峰值对网格敏感，尚未验证强度。", 11)
    fig.savefig(target, dpi=150)
    plt.close(fig)


def run(mesh, out, force=1.2, young=2000., nu=.35, resume=None):
    import tetgen

    part = trimesh.load_mesh(mesh)
    if not part.is_volume or part.body_count != 1:
        raise ValueError("Expected one closed front bow STL in assembly coordinates")
    report = dict(mesh=mesh.name, sha256=hashlib.sha256(mesh.read_bytes()).hexdigest(),
                  tetgen=tetgen.__version__, young_mpa=young, poisson=nu, force_n_each=force,
                  stl_volume_mm3=float(part.volume), reference=cantilever(), levels=[],
                  assumptions=["Uniform effective isotropic solid. Hypothetical modulus and Poisson ratio.",
                               "Both bore walls clamped. Uniform +Z pressure over clipped hub seats.",
                               "Linear statics only. No preload, contact, vibration, fatigue or flight assessment.",
                               "Mesh-sensitive peak stresses are not a strength rating."])
    if resume is not None:
        previous = json.loads((resume/"audit.json").read_bytes())
        if len(previous["levels"]) != 3 or any(report[k] != previous[k] for k in
                ("sha256", "young_mpa", "poisson", "force_n_each")):
            raise ValueError("Expected matching three-level study")
        report["levels"] = previous["levels"]
        with np.load(resume/"fields.npz") as data:
            x, e = refine_marked(data["nodes_mm"], data["cells"], _mark(data, nu, .35), longest=True)
        levels = [3]
    else:
        points, elements, *_ = tetgen.TetGen(part.vertices, part.faces).tetrahedralize(switches="pQ")
        x, e = quadratic(points, elements)
        levels = range(3)
    for level in levels:
        if level == 1:
            x, e = refine(x, e)
        if level == 2:
            x, e = refine_marked(x, e, _mark(data, nu))
        print(f"Level {level+1}: {len(e)} elements, {len(x)} nodes", flush=True)
        row, data = assess(x, e, force, young, nu, part.volume)
        row["mesh"] = ["initial", "uniform_octasection", "local_80pct_strain_energy",
                       "longest_edge_35pct_strain_energy"][level]
        report["levels"].append(row)
        print(json.dumps(row), flush=True)
    coarse, fine = report["levels"][-2:]
    report["change_pct_of_fine"] = {k: 100*abs(fine[k]-coarse[k])/fine[k]
                                    for k in ("mean_pad_z_mm", "max_displacement_mm", "vm_p99_mpa", "vm_max_mpa")}
    out.mkdir(exist_ok=False, parents=True)
    np.savez_compressed(out/"fields.npz", **data)
    (out/"audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    plot(report, data, out/"fields.png")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mesh", type=Path, default=Path("benchmark_out/engineering/airframe/parts/bow_fore.stl"))
    parser.add_argument("--out", type=Path, default=Path("benchmark_out/engineering/fea"))
    parser.add_argument("--force-n", type=float, default=1.2)
    parser.add_argument("--resume", type=Path, help="Extend a matching three-level run by one local refinement")
    args = parser.parse_args()
    run(args.mesh, args.out, args.force_n, resume=args.resume)
