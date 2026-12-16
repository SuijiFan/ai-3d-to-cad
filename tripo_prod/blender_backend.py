"""Headless Blender 5.3 backend for SDF constant-wall shelling, clean render export, and Class-A Zebra QA."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import tempfile
from typing import Any, Dict, List, Optional, Tuple


def _run_blender_script(
    blender_exe: str,
    script_body: str,
    timeout_s: int = 240,
) -> Tuple[int, str, str]:
    with tempfile.NamedTemporaryFile("w", suffix=".py", delete=False, encoding="utf-8") as tf:
        tf.write(script_body)
        script_path = Path(tf.name)
    try:
        proc = subprocess.run(
            [blender_exe, "-b", "--factory-startup", "--python", str(script_path)],
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
        return proc.returncode, proc.stdout, proc.stderr
    finally:
        try:
            script_path.unlink()
        except OSError:
            pass


def run_blender_sdf_shell(
    blender_exe: str,
    in_stl: Path,
    out_stl: Path,
    wall_mm: float,
    voxel_mm: float,
    open_bottom: bool = False,
    drain_hole_mm: Optional[float] = None,
    fillet_iters: int = 0,
    mean_iters: int = 1,
) -> Dict[str, Any]:
    """Hollow a watertight STL using Blender Geometry Nodes SDF grid with exact constant wall thickness."""
    in_p = str(in_stl.resolve()).replace("\\", "/")
    out_p = str(out_stl.resolve()).replace("\\", "/")
    stats_p = str((out_stl.parent / "_sdf_stats.json").resolve()).replace("\\", "/")

    # Scale input mm -> meters (*0.001) inside Blender for numerical stability, then export back in mm (*1000)
    script = f"""
import json, math, bpy, bmesh
from mathutils import Vector

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.stl_import(filepath={in_p!r}, global_scale=0.001)
obj = bpy.context.selected_objects[0]
bpy.ops.object.select_all(action="DESELECT")
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)

wall_m = {float(wall_mm)} * 0.001
vox_m = {float(voxel_mm)} * 0.001
band = max(14, int(math.ceil(wall_m / vox_m)) + 10)
open_bottom = {bool(open_bottom)}
drain_r_m = {float(drain_hole_mm) * 0.0005 if drain_hole_mm else 0.0}
fillet_iters = {int(fillet_iters)}
mean_iters = {int(mean_iters)}

bbox = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
min_z = min(c.z for c in bbox)
max_z = max(c.z for c in bbox)
cx = 0.5 * (min(c.x for c in bbox) + max(c.x for c in bbox))
cy = 0.5 * (min(c.y for c in bbox) + max(c.y for c in bbox))
sx = max(c.x for c in bbox) - min(c.x for c in bbox)
sy = max(c.y for c in bbox) - min(c.y for c in bbox)

slab = None
inner_min_z = min_z + wall_m
drop_total = wall_m * 1.4
slice_h = max(wall_m * 0.7, 2.5 * vox_m)
if open_bottom:
    # Probe the eroded inner core lowest Z first so we only punch the interior bottom slice downward
    tmp_mod = obj.modifiers.new("OffProbe", "NODES")
    nt0 = bpy.data.node_groups.new("OffProbeTree", "GeometryNodeTree")
    tmp_mod.node_group = nt0
    nt0.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    nt0.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    gi0, go0 = nt0.nodes.new("NodeGroupInput"), nt0.nodes.new("NodeGroupOutput")
    m0 = nt0.nodes.new("GeometryNodeMeshToSDFGrid")
    m0.inputs["Voxel Size"].default_value = vox_m
    m0.inputs["Band Width"].default_value = band
    o0 = nt0.nodes.new("GeometryNodeSDFGridOffset")
    o0.inputs["Distance"].default_value = -wall_m
    g0 = nt0.nodes.new("GeometryNodeGridToMesh")
    g0.inputs["Threshold"].default_value = 0.0
    nt0.links.new(gi0.outputs[0], m0.inputs["Mesh"])
    nt0.links.new(m0.outputs["SDF Grid"], o0.inputs["Grid"])
    nt0.links.new(o0.outputs["Grid"], g0.inputs["Grid"])
    nt0.links.new(g0.outputs["Mesh"], go0.inputs[0])
    deps0 = bpy.context.evaluated_depsgraph_get()
    ev0 = obj.evaluated_get(deps0)
    me0 = ev0.to_mesh()
    if len(me0.vertices) > 0:
        inner_min_z = min(v.co.z for v in me0.vertices)
    ev0.to_mesh_clear()
    obj.modifiers.remove(tmp_mod)

    slab_top = inner_min_z + slice_h
    slab_h = max(slab_top - (min_z - wall_m), vox_m * 2.0)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(cx, cy, min_z - wall_m + 0.5 * slab_h))
    slab = bpy.context.active_object
    slab.scale = (sx + 4.0 * wall_m, sy + 4.0 * wall_m, slab_h)
    bpy.ops.object.transform_apply(scale=True)
    drop_total = max((inner_min_z - min_z) + wall_m * 0.8, wall_m * 1.4)

mod = obj.modifiers.new("SDFShell", "NODES")
nt = bpy.data.node_groups.new("SDFShellTree", "GeometryNodeTree")
mod.node_group = nt
nt.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
nt.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")

gin = nt.nodes.new("NodeGroupInput")
gout = nt.nodes.new("NodeGroupOutput")

m2s = nt.nodes.new("GeometryNodeMeshToSDFGrid")
m2s.inputs["Voxel Size"].default_value = vox_m
m2s.inputs["Band Width"].default_value = band
nt.links.new(gin.outputs[0], m2s.inputs["Mesh"])

off = nt.nodes.new("GeometryNodeSDFGridOffset")
off.inputs["Distance"].default_value = -wall_m
nt.links.new(m2s.outputs["SDF Grid"], off.inputs["Grid"])

inner_cut_out = off.outputs["Grid"]
if open_bottom and slab is not None:
    # Intersect inner core with bottom slab, sweep downward copies, and union back into inner core
    oi_s = nt.nodes.new("GeometryNodeObjectInfo")
    oi_s.transform_space = 'RELATIVE'
    oi_s.inputs["Object"].default_value = slab
    s_m2s = nt.nodes.new("GeometryNodeMeshToSDFGrid")
    s_m2s.inputs["Voxel Size"].default_value = vox_m
    s_m2s.inputs["Band Width"].default_value = band
    nt.links.new(oi_s.outputs["Geometry"], s_m2s.inputs["Mesh"])

    inter = nt.nodes.new("GeometryNodeSDFGridBoolean")
    inter.operation = "INTERSECT"
    nt.links.new(off.outputs["Grid"], inter.inputs["Grid 2"])
    nt.links.new(s_m2s.outputs["SDF Grid"], inter.inputs["Grid 2"])

    g2m_in = nt.nodes.new("GeometryNodeGridToMesh")
    g2m_in.inputs["Threshold"].default_value = 0.0
    nt.links.new(inter.outputs["Grid"], g2m_in.inputs["Grid"])

    n_steps = max(2, int(math.ceil(drop_total / max(slice_h * 0.65, vox_m))))
    jg = nt.nodes.new("GeometryNodeJoinGeometry")
    for k in range(1, n_steps + 1):
        tr_in = nt.nodes.new("GeometryNodeTransform")
        tr_in.inputs["Translation"].default_value = (0.0, 0.0, -drop_total * (k / n_steps))
        nt.links.new(g2m_in.outputs["Mesh"], tr_in.inputs["Geometry"])
        nt.links.new(tr_in.outputs["Geometry"], jg.inputs["Geometry"])

    m2s_in2 = nt.nodes.new("GeometryNodeMeshToSDFGrid")
    m2s_in2.inputs["Voxel Size"].default_value = vox_m
    m2s_in2.inputs["Band Width"].default_value = band
    nt.links.new(jg.outputs["Geometry"], m2s_in2.inputs["Mesh"])

    un_in = nt.nodes.new("GeometryNodeSDFGridBoolean")
    un_in.operation = "UNION"
    nt.links.new(off.outputs["Grid"], un_in.inputs["Grid 2"])
    nt.links.new(m2s_in2.outputs["SDF Grid"], un_in.inputs["Grid 2"])
    inner_cut_out = un_in.outputs["Grid"]

if mean_iters > 0:
    mn = nt.nodes.new("GeometryNodeSDFGridMean")
    mn.inputs["Width"].default_value = 1
    mn.inputs["Iterations"].default_value = mean_iters
    nt.links.new(inner_cut_out, mn.inputs["Grid"])
    inner_cut_out = mn.outputs["Grid"]

diff = nt.nodes.new("GeometryNodeSDFGridBoolean")
diff.operation = "DIFFERENCE"
nt.links.new(m2s.outputs["SDF Grid"], diff.inputs["Grid 1"])
nt.links.new(inner_cut_out, diff.inputs["Grid 2"])

cur_grid_out = diff.outputs["Grid"]

if (not open_bottom) and drain_r_m > 0:
    cut_h = wall_m * 2.5 + 4.0 * vox_m
    bpy.ops.mesh.primitive_cylinder_add(vertices=48, radius=drain_r_m, depth=cut_h, location=(cx, cy, min_z + wall_m * 0.5))
    cutter = bpy.context.active_object
    obj_info = nt.nodes.new("GeometryNodeObjectInfo")
    obj_info.transform_space = 'RELATIVE'
    obj_info.inputs["Object"].default_value = cutter
    c_m2s = nt.nodes.new("GeometryNodeMeshToSDFGrid")
    c_m2s.inputs["Voxel Size"].default_value = vox_m
    c_m2s.inputs["Band Width"].default_value = band
    nt.links.new(obj_info.outputs["Geometry"], c_m2s.inputs["Mesh"])

    diff2 = nt.nodes.new("GeometryNodeSDFGridBoolean")
    diff2.operation = "DIFFERENCE"
    nt.links.new(cur_grid_out, diff2.inputs["Grid 1"])
    nt.links.new(c_m2s.outputs["SDF Grid"], diff2.inputs["Grid 2"])
    cur_grid_out = diff2.outputs["Grid"]

if fillet_iters > 0:
    fil = nt.nodes.new("GeometryNodeSDFGridFillet")
    fil.inputs["Iterations"].default_value = fillet_iters
    nt.links.new(cur_grid_out, fil.inputs["Grid"])
    cur_grid_out = fil.outputs["Grid"]

g2m = nt.nodes.new("GeometryNodeGridToMesh")
g2m.inputs["Threshold"].default_value = 0.0
g2m.inputs["Adaptivity"].default_value = 0.02
nt.links.new(cur_grid_out, g2m.inputs["Grid"])
nt.links.new(g2m.outputs["Mesh"], gout.inputs[0])

bpy.ops.object.select_all(action="DESELECT")
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.object.modifier_apply(modifier=mod.name)

# Remove cutters
for o in list(bpy.data.objects):
    if o != obj:
        bpy.data.objects.remove(o, do_unlink=True)

# Keep main connected component(s) >= 2% of largest island using fast numpy BFS over polygons
if len(obj.data.polygons) > 0:
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.verts.ensure_lookup_table()
    visited = [False] * len(bm.verts)
    components = []
    for v in bm.verts:
        if visited[v.index]:
            continue
        comp = []
        stack = [v]
        visited[v.index] = True
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for e in cur.link_edges:
                ov = e.other_vert(cur)
                if not visited[ov.index]:
                    visited[ov.index] = True
                    stack.append(ov)
        components.append(comp)

    if len(components) > 1:
        max_len = max(len(c) for c in components)
        del_verts = [v for c in components if len(c) < max(64, int(0.02 * max_len)) for v in c]
        if del_verts:
            bmesh.ops.delete(bm, geom=del_verts, context="VERTS")
            bm.to_mesh(obj.data)
    bm.free()
    n_comp = len(components)
else:
    n_comp = 0

# Export back in mm
bpy.ops.object.select_all(action="DESELECT")
obj.select_set(True)
bpy.ops.wm.stl_export(filepath={out_p!r}, export_selected_objects=True, global_scale=1000.0)

stats = {{"verts": len(obj.data.vertices), "faces": len(obj.data.polygons), "components_kept": n_comp}}
with open({stats_p!r}, "w", encoding="utf-8") as fh:
    json.dump(stats, fh)
"""
    rc, stdout, stderr = _run_blender_script(blender_exe, script, timeout_s=240)
    stats_file = out_stl.parent / "_sdf_stats.json"
    stats: Dict[str, Any] = {}
    if stats_file.exists():
        stats = json.loads(stats_file.read_text(encoding="utf-8"))
        try:
            stats_file.unlink()
        except OSError:
            pass
    if rc != 0 or not out_stl.exists():
        raise RuntimeError(f"Blender SDF shell failed (rc={rc}):\n{stderr}\n{stdout}")
    return stats


def run_blender_render_export(
    blender_exe: str,
    in_stl_mm: Path,
    out_blend: Optional[Path],
    out_glb: Optional[Path],
    crease_angle_deg: float = 28.0,
    quad_remesh_faces: Optional[int] = None,
    render_max_faces: int = 150000,
    source_profile: Optional[str] = None,
    part_npz: Optional[Path] = None,
    part_names: Optional[List[str]] = None,
    source_glb_path: Optional[Path] = None,
    source_to_render_matrix_m: Optional[Any] = None,
    preserve_textures: bool = False,
    texture_bake_res: int = 2048,
) -> Dict[str, Any]:
    """Import mm mesh into Blender (m scale), decimate/quad-recover if needed, mark sharp creases, assign materials, UV unwrap, optionally bake 4-map PBR textures, save .blend/.glb."""
    in_p = str(in_stl_mm.resolve()).replace("\\", "/")
    blend_p = str(out_blend.resolve()).replace("\\", "/") if out_blend else ""
    glb_p = str(out_glb.resolve()).replace("\\", "/") if out_glb else ""
    part_p = str(part_npz.resolve()).replace("\\", "/") if part_npz else ""
    part_names_list = [str(x) for x in (part_names or [])]
    src_p = str(source_glb_path.resolve()).replace("\\", "/") if source_glb_path else ""
    src_mat_list = (
        [[float(c) for c in row] for row in source_to_render_matrix_m]
        if source_to_render_matrix_m is not None
        else None
    )
    stats_p = str((in_stl_mm.parent / "_render_exp_stats.json").resolve()).replace("\\", "/")

    script = f"""
import json, math, os, bpy, bmesh
import numpy as np
from mathutils import Matrix, Vector
from mathutils.kdtree import KDTree

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.scene.unit_settings.system = 'METRIC'
bpy.context.scene.unit_settings.scale_length = 1.0

bpy.ops.wm.stl_import(filepath={in_p!r}, global_scale=0.001)
obj = bpy.context.selected_objects[0]
obj.name = "Product_Optimized"
bpy.ops.object.select_all(action="DESELECT")
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)

quad_target = {int(quad_remesh_faces) if quad_remesh_faces else 0}
render_max_faces = {int(render_max_faces) if render_max_faces is not None else 0}
source_profile = {source_profile!r}
quad_applied = False
render_decimated_from = 0
quads_restored = 0

if quad_target > 0:
    try:
        bpy.ops.object.quadriflow_remesh(
            use_mesh_symmetry=False,
            use_preserve_sharp=True,
            use_preserve_boundary=True,
            preserve_attributes=False,
            smooth_normals=False,
            mode='FACES',
            target_faces=quad_target,
        )
        quad_applied = True
    except Exception as exc:
        print("Quadriflow skipped:", exc)
elif render_max_faces > 0 and len(obj.data.polygons) > render_max_faces:
    render_decimated_from = len(obj.data.polygons)
    dec = obj.modifiers.new("RenderProxyDecimate", "DECIMATE")
    dec.decimate_type = 'COLLAPSE'
    dec.ratio = max(0.02, float(render_max_faces) / float(render_decimated_from))
    dec.use_collapse_triangulate = True
    bpy.ops.object.modifier_apply(modifier=dec.name)

# Mark sharp edges by dihedral angle & set smooth shading + WeightedNormal
thresh = math.radians({float(crease_angle_deg)})
bm = bmesh.new()
bm.from_mesh(obj.data)
bm.edges.ensure_lookup_table()
sharp_count = 0
for e in bm.edges:
    if len(e.link_faces) == 2:
        ang = e.calc_face_angle(0.0)
        if ang >= thresh:
            e.smooth = False
            sharp_count += 1
        else:
            e.smooth = True
    else:
        e.smooth = False
for f in bm.faces:
    f.smooth = True
bm.to_mesh(obj.data)
bm.free()

# Restore clean quad topology when adapting Tripo P2 low-poly meshes (when not using Quadriflow)
if source_profile == "tripo_p2_quad" and not quad_applied and len(obj.data.polygons) > 0:
    try:
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        bpy.ops.mesh.tris_convert_to_quads(
            face_threshold=math.radians(15.0),
            shape_threshold=math.radians(25.0),
            uvs=True,
            materials=True,
        )
        bpy.ops.object.mode_set(mode='OBJECT')
        quads_restored = sum(1 for p in obj.data.polygons if len(p.vertices) == 4)
    except Exception as exc:
        bpy.ops.object.mode_set(mode='OBJECT')
        print("Tris-to-quads skipped:", exc)

# Weighted Normal modifier keeps planar A-faces dead flat while shading bevels cleanly
wn = obj.modifiers.new("WeightedNormal", "WEIGHTED_NORMAL")
wn.keep_sharp = True

# Assign multi-material industrial finishes per semantic/native part when available, otherwise unified studio material
part_p = {part_p!r}
part_names = {part_names_list!r}
if part_p and os.path.exists(part_p):
    data = np.load(part_p)
    cents = data["centroids_m"]
    pids = data["part_ids"]
    n_parts = max(int(data["n_parts"]), 1)
    palette = [
        ("Part_00_Alum", (0.78, 0.79, 0.81, 1.0), 0.10, 0.36),
        ("Part_01_Slate", (0.36, 0.39, 0.44, 1.0), 0.16, 0.32),
        ("Part_02_Ceramic", (0.87, 0.85, 0.82, 1.0), 0.02, 0.28),
        ("Part_03_Titanium", (0.62, 0.60, 0.57, 1.0), 0.35, 0.34),
        ("Part_04_Charcoal", (0.24, 0.25, 0.28, 1.0), 0.12, 0.40),
        ("Part_05_Bronze", (0.58, 0.49, 0.40, 1.0), 0.28, 0.35),
    ]
    for idx_m in range(n_parts):
        mname, col, met, rgh = palette[idx_m % len(palette)]
        if n_parts > len(palette) and idx_m >= len(palette):
            mname = f"Part_{{idx_m:02d}}"
        if idx_m < len(part_names) and part_names[idx_m]:
            mname = str(part_names[idx_m])
        mat = bpy.data.materials.new(mname)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = col
            bsdf.inputs["Metallic"].default_value = met
            bsdf.inputs["Roughness"].default_value = rgh
        obj.data.materials.append(mat)
    if len(cents) > 0:
        kd = KDTree(len(cents))
        for idx_c in range(len(cents)):
            c_v = cents[idx_c]
            kd.insert((float(c_v[0]), float(c_v[1]), float(c_v[2])), idx_c)
        kd.balance()
        for poly in obj.data.polygons:
            _, hit_i, _ = kd.find(poly.center)
            pid_v = int(pids[hit_i])
            if 0 <= pid_v < n_parts:
                poly.material_index = pid_v
else:
    mat = bpy.data.materials.new("Product_Studio")
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = (0.78, 0.79, 0.81, 1.0)
        bsdf.inputs["Metallic"].default_value = 0.05
        bsdf.inputs["Roughness"].default_value = 0.36
    obj.data.materials.append(mat)

# Smart UV project on meshes under 200k faces
uv_done = False
if len(obj.data.polygons) <= 200000:
    try:
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        bpy.ops.uv.smart_project(angle_limit=math.radians(66.0), island_margin=0.02)
        bpy.ops.object.mode_set(mode='OBJECT')
        uv_done = True
    except Exception as exc:
        bpy.ops.object.mode_set(mode='OBJECT')
        print("UV skipped:", exc)

# Optional Tripo 3.5 Selected-to-Active 4-Channel PBR texture transfer (BaseColor, Roughness, Metallic, Normal)
textures_preserved = False
baked_maps = []
tex_bake_note = ""
src_p = {src_p!r}
src_mat_list = {src_mat_list!r}
want_bake = {bool(preserve_textures)}
bake_res = {int(texture_bake_res)}
if want_bake and uv_done and src_p and os.path.exists(src_p):
    pre_objs = set(bpy.data.objects)
    try:
        bpy.ops.import_scene.gltf(filepath=src_p)
        new_objs = [o for o in bpy.data.objects if o not in pre_objs]
        src_meshes = [o for o in new_objs if o.type == 'MESH' and len(o.data.polygons) > 0]
        if src_meshes:
            bpy.ops.object.select_all(action="DESELECT")
            for o in src_meshes:
                o.select_set(True)
            bpy.context.view_layer.objects.active = src_meshes[0]
            bpy.ops.object.parent_clear(type='CLEAR_KEEP_TRANSFORM')
            bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
            if len(src_meshes) > 1:
                bpy.ops.object.join()
            src_obj = bpy.context.active_object
            src_obj.name = "Source_Textured"
            if src_mat_list is not None:
                src_obj.matrix_world = Matrix(src_mat_list)
                bpy.ops.object.select_all(action="DESELECT")
                src_obj.select_set(True)
                bpy.context.view_layer.objects.active = src_obj
                bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

            # Delete non-mesh import empties
            for o in list(new_objs):
                if o != src_obj and o.name in bpy.data.objects:
                    bpy.data.objects.remove(o, do_unlink=True)

            def _bounds_stats(o_b):
                pts_b = [o_b.matrix_world @ Vector(c) for c in o_b.bound_box]
                mn = Vector((min(p.x for p in pts_b), min(p.y for p in pts_b), min(p.z for p in pts_b)))
                mx = Vector((max(p.x for p in pts_b), max(p.y for p in pts_b), max(p.z for p in pts_b)))
                return 0.5 * (mn + mx), (mx - mn).length

            c_obj, d_obj = _bounds_stats(obj)
            c_src, d_src = _bounds_stats(src_obj)
            aligned_ok = ((c_obj - c_src).length <= 0.25 * max(d_obj, 1e-4)) and (0.60 <= (d_src / max(d_obj, 1e-4)) <= 1.65)
            has_tex = any(
                (n.type == 'TEX_IMAGE' and n.image is not None)
                for m in src_obj.data.materials if m and m.use_nodes
                for n in m.node_tree.nodes
            )
            has_rough_tex = any(
                (bs.inputs.get("Roughness") is not None and bs.inputs["Roughness"].is_linked)
                for m in src_obj.data.materials if m and m.use_nodes
                for bs in [m.node_tree.nodes.get("Principled BSDF")] if bs is not None
            )
            has_metal_tex = any(
                (bs.inputs.get("Metallic") is not None and bs.inputs["Metallic"].is_linked)
                for m in src_obj.data.materials if m and m.use_nodes
                for bs in [m.node_tree.nodes.get("Principled BSDF")] if bs is not None
            )
            has_norm_tex = any(
                (bs.inputs.get("Normal") is not None and bs.inputs["Normal"].is_linked)
                for m in src_obj.data.materials if m and m.use_nodes
                for bs in [m.node_tree.nodes.get("Principled BSDF")] if bs is not None
            )
            has_vcol = len(getattr(src_obj.data, "color_attributes", [])) > 0
            if has_vcol:
                if len(src_obj.data.materials) == 0:
                    vc_mat = bpy.data.materials.new("VC_Source_Mat")
                    vc_mat.use_nodes = True
                    src_obj.data.materials.append(vc_mat)
                attr_name = src_obj.data.color_attributes[0].name
                for smat in src_obj.data.materials:
                    if not smat or not smat.use_nodes:
                        continue
                    snt = smat.node_tree
                    sbs = snt.nodes.get("Principled BSDF")
                    if sbs and "Base Color" in sbs.inputs and not sbs.inputs["Base Color"].is_linked:
                        attr_n = snt.nodes.new("ShaderNodeAttribute")
                        attr_n.attribute_name = attr_name
                        snt.links.new(attr_n.outputs["Color"], sbs.inputs["Base Color"])
            has_color_source = bool(has_tex or has_vcol)
            if not aligned_ok:
                tex_bake_note = f"alignment_mismatch dist={{(c_obj - c_src).length:.4f}} ratio={{d_src / max(d_obj, 1e-4):.3f}}"
            elif not has_color_source:
                tex_bake_note = "no_source_image_or_vertex_colors"
            else:
                if (not has_tex) and has_vcol:
                    tex_bake_note = "baked_from_vertex_colors"
                sc = bpy.context.scene
                sc.render.engine = 'CYCLES'
                sc.cycles.device = 'CPU'
                sc.cycles.samples = 8
                sc.render.bake.use_selected_to_active = True
                sc.render.bake.cage_extrusion = max(0.004, 0.015 * max(d_obj, 0.05))
                sc.render.bake.margin = 8
                sc.render.bake.use_pass_direct = False
                sc.render.bake.use_pass_indirect = False
                sc.render.bake.use_pass_color = True

                baked_mat = bpy.data.materials.new("Tripo_Baked_PBR")
                baked_mat.use_nodes = True
                bnt = baked_mat.node_tree
                bbsdf = bnt.nodes.get("Principled BSDF")
                obj.data.materials.clear()
                obj.data.materials.append(baked_mat)

                # 1. Bake Normal map when source has normal texture or geometry was decimated/quad-remeshed
                tex_n = None
                if has_norm_tex or render_decimated_from > 0 or quad_applied:
                    sc.render.bake.normal_space = 'TANGENT'
                    tex_n = bnt.nodes.new("ShaderNodeTexImage")
                    img_n = bpy.data.images.new("Baked_Normal", bake_res, bake_res)
                    img_n.colorspace_settings.name = 'Non-Color'
                    tex_n.image = img_n
                    bnt.nodes.active = tex_n
                    bpy.ops.object.select_all(action="DESELECT")
                    src_obj.select_set(True)
                    obj.select_set(True)
                    bpy.context.view_layer.objects.active = obj
                    bpy.ops.object.bake(type='NORMAL')
                    img_n.pack()
                    baked_maps.append("Normal")

                # 2. Bake Roughness BEFORE altering Metallic on source
                tex_r = None
                if has_rough_tex:
                    tex_r = bnt.nodes.new("ShaderNodeTexImage")
                    img_r = bpy.data.images.new("Baked_Roughness", bake_res, bake_res)
                    img_r.colorspace_settings.name = 'Non-Color'
                    tex_r.image = img_r
                    bnt.nodes.active = tex_r
                    bpy.ops.object.select_all(action="DESELECT")
                    src_obj.select_set(True)
                    obj.select_set(True)
                    bpy.context.view_layer.objects.active = obj
                    bpy.ops.object.bake(type='ROUGHNESS')
                    img_r.pack()
                    baked_maps.append("Roughness")

                # 3. Bake Metallic via EMIT channel if source has metallicRoughness texture links
                tex_m = None
                scalar_metallic = 0.05
                if has_metal_tex:
                    saved_em_info = []
                    for smat in src_obj.data.materials:
                        if not smat or not smat.use_nodes:
                            continue
                        snt = smat.node_tree
                        sbs = snt.nodes.get("Principled BSDF")
                        if not sbs:
                            continue
                        em_col = sbs.inputs.get("Emission Color") or sbs.inputs.get("Emission")
                        em_str = sbs.inputs.get("Emission Strength")
                        met_in = sbs.inputs.get("Metallic")
                        old_links = [(l.from_socket, l.to_socket) for l in list(em_col.links)] if em_col else []
                        old_em_val = tuple(em_col.default_value) if em_col else None
                        old_em_str = float(em_str.default_value) if em_str else 0.0
                        saved_em_info.append((smat, sbs, em_col, em_str, old_links, old_em_val, old_em_str))
                        if em_col is not None and em_str is not None and met_in is not None:
                            for l in list(em_col.links):
                                snt.links.remove(l)
                            if met_in.is_linked:
                                snt.links.new(met_in.links[0].from_socket, em_col)
                            else:
                                mv = float(met_in.default_value)
                                em_col.default_value = (mv, mv, mv, 1.0)
                            em_str.default_value = 1.0

                    tex_m = bnt.nodes.new("ShaderNodeTexImage")
                    img_m = bpy.data.images.new("Baked_Metallic", bake_res, bake_res)
                    img_m.colorspace_settings.name = 'Non-Color'
                    tex_m.image = img_m
                    bnt.nodes.active = tex_m
                    bpy.ops.object.select_all(action="DESELECT")
                    src_obj.select_set(True)
                    obj.select_set(True)
                    bpy.context.view_layer.objects.active = obj
                    bpy.ops.object.bake(type='EMIT')
                    img_m.pack()
                    baked_maps.append("Metallic")

                    # Restore Emission sockets on source materials
                    for smat, sbs, em_col, em_str, old_links, old_em_val, old_em_str in saved_em_info:
                        if em_col is not None:
                            for l in list(em_col.links):
                                smat.node_tree.links.remove(l)
                            for fs, ts in old_links:
                                smat.node_tree.links.new(fs, ts)
                            if old_em_val is not None:
                                em_col.default_value = old_em_val
                        if em_str is not None:
                            em_str.default_value = old_em_str
                else:
                    # Preserve non-default scalar metallic if roughness was linked, else avoid glTF default=1.0 trap on diffuse-only
                    for smat in src_obj.data.materials:
                        if smat and smat.use_nodes:
                            sbs = smat.node_tree.nodes.get("Principled BSDF")
                            if sbs and "Metallic" in sbs.inputs:
                                mv = float(sbs.inputs["Metallic"].default_value)
                                if mv < 0.99 or has_rough_tex:
                                    scalar_metallic = mv
                                break

                # 4. Clear Metallic / Emission interference on temp source materials so DIFFUSE yields exact BaseColor albedo
                for smat in src_obj.data.materials:
                    if not smat or not smat.use_nodes:
                        continue
                    sbs = smat.node_tree.nodes.get("Principled BSDF")
                    if sbs:
                        if "Metallic" in sbs.inputs:
                            for lk in list(sbs.inputs["Metallic"].links):
                                smat.node_tree.links.remove(lk)
                            sbs.inputs["Metallic"].default_value = 0.0
                        if "Emission Strength" in sbs.inputs:
                            sbs.inputs["Emission Strength"].default_value = 0.0

                tex_c = bnt.nodes.new("ShaderNodeTexImage")
                img_c = bpy.data.images.new("Baked_BaseColor", bake_res, bake_res)
                tex_c.image = img_c
                bnt.nodes.active = tex_c
                bpy.ops.object.select_all(action="DESELECT")
                src_obj.select_set(True)
                obj.select_set(True)
                bpy.context.view_layer.objects.active = obj
                bpy.ops.object.bake(type='DIFFUSE')
                img_c.pack()
                baked_maps.append("BaseColor")

                # Link all baked maps ONLY after every bake finishes (avoids circular dependency)
                bnt.links.new(tex_c.outputs["Color"], bbsdf.inputs["Base Color"])
                if tex_r is not None and "Roughness" in bbsdf.inputs:
                    bnt.links.new(tex_r.outputs["Color"], bbsdf.inputs["Roughness"])
                else:
                    bbsdf.inputs["Roughness"].default_value = 0.38
                if tex_m is not None and "Metallic" in bbsdf.inputs:
                    bnt.links.new(tex_m.outputs["Color"], bbsdf.inputs["Metallic"])
                else:
                    bbsdf.inputs["Metallic"].default_value = scalar_metallic
                if tex_n is not None and "Normal" in bbsdf.inputs:
                    nmap = bnt.nodes.new("ShaderNodeNormalMap")
                    nmap.space = 'TANGENT'
                    bnt.links.new(tex_n.outputs["Color"], nmap.inputs["Color"])
                    bnt.links.new(nmap.outputs["Normal"], bbsdf.inputs["Normal"])
                textures_preserved = True

            if src_obj.name in bpy.data.objects:
                bpy.data.objects.remove(src_obj, do_unlink=True)
        else:
            for o in list(new_objs):
                if o.name in bpy.data.objects:
                    bpy.data.objects.remove(o, do_unlink=True)
            tex_bake_note = "no_source_mesh_objects"
    except Exception as exc:
        tex_bake_note = f"bake_error: {{exc}}"
        for o in list(bpy.data.objects):
            if o not in pre_objs and o != obj and o.name in bpy.data.objects:
                bpy.data.objects.remove(o, do_unlink=True)

bpy.ops.object.select_all(action="DESELECT")
obj.select_set(True)
bpy.context.view_layer.objects.active = obj

if {bool(out_blend)}:
    bpy.ops.wm.save_as_mainfile(filepath={blend_p!r})

if {bool(out_glb)}:
    bpy.ops.export_scene.gltf(
        filepath={glb_p!r},
        export_format='GLB',
        export_apply=True,
        export_normals=True,
        export_texcoords=uv_done,
        export_image_format='AUTO',
    )

with open({stats_p!r}, "w", encoding="utf-8") as fh:
    json.dump({{
        "verts": len(obj.data.vertices),
        "faces": len(obj.data.polygons),
        "sharp_edges": sharp_count,
        "material_slots": len(obj.data.materials),
        "quad_remesh_applied": quad_applied,
        "render_decimated_from": render_decimated_from,
        "quads_restored": quads_restored,
        "uv_generated": uv_done,
        "textures_preserved": textures_preserved,
        "baked_maps": baked_maps,
        "bake_res": bake_res if textures_preserved else 0,
        "texture_bake_note": tex_bake_note,
    }}, fh)
"""
    rc, stdout, stderr = _run_blender_script(blender_exe, script, timeout_s=360)
    stats_file = in_stl_mm.parent / "_render_exp_stats.json"
    stats: Dict[str, Any] = {}
    if stats_file.exists():
        stats = json.loads(stats_file.read_text(encoding="utf-8"))
        try:
            stats_file.unlink()
        except OSError:
            pass
    if rc != 0:
        raise RuntimeError(f"Blender render export failed (rc={rc}):\n{stderr}\n{stdout}")
    return stats


def run_blender_workbench_4views(
    blender_exe: str,
    input_mesh_path: Path,
    out_dir: Path,
    width: int = 1280,
    height: int = 960,
) -> Dict[str, Any]:
    """Render 4-view matte Workbench Clay + Cavity contact sheet for any heavy Tripo 3.5 / CAD asset."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    in_p = str(Path(input_mesh_path).resolve()).replace("\\", "/")
    out_p = str(out_dir.resolve()).replace("\\", "/")
    suffix = Path(input_mesh_path).suffix.lower()

    script = f"""
import math, os, bpy
from mathutils import Vector

bpy.ops.wm.read_factory_settings(use_empty=True)
ext = {suffix!r}
if ext in (".glb", ".gltf"):
    bpy.ops.import_scene.gltf(filepath={in_p!r}, merge_vertices=True)
elif ext == ".stl":
    bpy.ops.wm.stl_import(filepath={in_p!r}, global_scale=0.001)
elif ext == ".obj":
    bpy.ops.wm.obj_import(filepath={in_p!r})
else:
    raise RuntimeError(f"Unsupported workbench preview extension: {{ext}}")

meshes = [o for o in bpy.context.scene.objects if o.type == "MESH" and len(o.data.polygons) > 0]
if not meshes:
    raise RuntimeError("No mesh geometry imported for workbench 4-view render")

pts = [o.matrix_world @ Vector(c) for o in meshes for c in o.bound_box]
lo = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
hi = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
center = (lo + hi) * 0.5
radius = max((hi - lo).length * 0.5, 1e-3)

cam_data = bpy.data.cameras.new("WB_Cam")
cam_data.lens = 50.0
cam = bpy.data.objects.new("WB_Cam", cam_data)
bpy.context.scene.collection.objects.link(cam)
bpy.context.scene.camera = cam

target = bpy.data.objects.new("WB_Target", None)
target.location = center
bpy.context.scene.collection.objects.link(target)
con = cam.constraints.new("TRACK_TO")
con.target = target
con.track_axis = "TRACK_NEGATIVE_Z"
con.up_axis = "UP_Y"

sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"
sc.display.shading.light = "STUDIO"
sc.display.shading.color_type = "SINGLE"
sc.display.shading.single_color = (0.78, 0.78, 0.78)
sc.display.shading.show_cavity = True
sc.render.film_transparent = True
sc.render.resolution_x = {int(width)}
sc.render.resolution_y = {int(height)}
sc.render.image_settings.file_format = "PNG"

dist = radius * 3.1
angles = [("front", 0.0), ("three_quarter", 38.0), ("side", 90.0), ("back", 180.0)]
for name, deg in angles:
    rad = math.radians(deg)
    cam.location = center + Vector((math.sin(rad) * dist, -math.cos(rad) * dist, radius * 0.45))
    sc.render.filepath = os.path.join({out_p!r}, f"view_{{name}}.png")
    bpy.ops.render.render(write_still=True)
"""
    # Convert 3MF / non-direct formats via trimesh STL before launching Blender if needed
    tmp_stl: Optional[Path] = None
    actual_in = Path(input_mesh_path)
    if suffix not in {".glb", ".gltf", ".stl", ".obj"}:
        from .tripo_v35_adapter import load_tripo_scene

        tmp_stl = out_dir / "_tmp_wb_preview.stl"
        _, combined_wb, _ = load_tripo_scene(actual_in)
        combined_wb.export(str(tmp_stl))
        in_p_rep = str(tmp_stl.resolve()).replace("\\", "/")
        script = script.replace(f"ext = {suffix!r}", "ext = '.stl'").replace(f"filepath={in_p!r}", f"filepath={in_p_rep!r}")

    try:
        rc, stdout, stderr = _run_blender_script(blender_exe, script, timeout_s=180)
        if rc != 0:
            raise RuntimeError(f"Blender workbench 4-view render failed (rc={rc}):\n{stderr}\n{stdout}")
    finally:
        if tmp_stl is not None and tmp_stl.exists():
            try:
                tmp_stl.unlink()
            except OSError:
                pass

    views = {
        name: str(out_dir / f"view_{name}.png")
        for name in ("front", "three_quarter", "side", "back")
        if (out_dir / f"view_{name}.png").is_file()
    }

    sheet_path = out_dir / "workbench_contact_sheet.png"
    if len(views) == 4:
        from PIL import Image, ImageDraw

        tw, th = 640, 480
        canvas = Image.new("RGBA", (tw * 2, th * 2 + 48), (242, 244, 248, 255))
        draw = ImageDraw.Draw(canvas)
        draw.rectangle([0, 0, tw * 2, 48], fill=(24, 28, 36, 255))
        draw.text((20, 16), f"TRIPO 3.5 WORKBENCH 4-VIEW CONTACT SHEET :: {Path(input_mesh_path).name}", fill=(248, 250, 252, 255))
        positions = [
            ("front", 0, 48, "FRONT (0 deg)"),
            ("three_quarter", tw, 48, "3/4 HERO (38 deg)"),
            ("side", 0, 48 + th, "SIDE (90 deg)"),
            ("back", tw, 48 + th, "BACK (180 deg)"),
        ]
        for key, px, py, lbl in positions:
            im = Image.open(views[key]).convert("RGBA").resize((tw, th), Image.Resampling.LANCZOS)
            bg = Image.new("RGBA", (tw, th), (248, 250, 252, 255))
            bg.alpha_composite(im)
            d_tile = ImageDraw.Draw(bg)
            d_tile.rectangle([10, 10, 210, 36], fill=(24, 28, 36, 220))
            d_tile.text((18, 16), lbl, fill=(255, 255, 255, 255))
            canvas.paste(bg, (px, py))
        canvas.convert("RGB").save(str(sheet_path), quality=95)

    return {
        "input_path": str(input_mesh_path),
        "views": views,
        "contact_sheet_png": str(sheet_path) if sheet_path.is_file() else None,
    }


def run_blender_quad_remesh_for_nurbs(
    blender_exe: str,
    in_stl_mm: Path,
    out_json: Path,
    target_quads: int = 1600,
    preserve_sharp: bool = False,
    mesh_genus: int = 0,
) -> Dict[str, Any]:
    """Generate a shrinkwrapped watertight all-quad control mesh in Blender for PN-Quad bicubic NURBS STEP."""
    in_p = str(in_stl_mm.resolve()).replace("\\", "/")
    out_p = str(out_json.resolve()).replace("\\", "/")
    high_genus = int(mesh_genus) >= 3
    script = f"""
import json, bpy

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.scene.unit_settings.system = 'METRIC'
bpy.context.scene.unit_settings.scale_length = 1.0

bpy.ops.wm.stl_import(filepath={in_p!r}, global_scale=0.001)
obj = bpy.context.selected_objects[0]
obj.name = "QuadWork"
bpy.ops.object.select_all(action='DESELECT')
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)

ref = obj.copy()
ref.data = obj.data.copy()
bpy.context.collection.objects.link(ref)
ref.name = "TargetRef"

diag_m = max(float(ref.dimensions.length), 0.01)
vox = float(min(max(diag_m / 215.0, 0.00075), 0.010)) if {high_genus} else float(min(max(diag_m / 130.0, 0.001), 0.015))

bpy.ops.object.select_all(action='DESELECT')
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
obj.data.remesh_voxel_size = vox
bpy.ops.object.voxel_remesh()

sm = obj.modifiers.new("PreSmooth", "SMOOTH")
sm.factor = {0.22 if high_genus else 0.5}
sm.iterations = {1 if high_genus else 2}
bpy.ops.object.modifier_apply(modifier=sm.name)

bpy.ops.object.mode_set(mode='EDIT')
bpy.ops.mesh.select_all(action='SELECT')
bpy.ops.mesh.normals_make_consistent(inside=False)
bpy.ops.mesh.quads_convert_to_tris(quad_method='BEAUTY', ngon_method='BEAUTY')
bpy.ops.object.mode_set(mode='OBJECT')

qres = bpy.ops.object.quadriflow_remesh(
    use_mesh_symmetry=False,
    use_preserve_sharp={bool(preserve_sharp)},
    use_preserve_boundary=False,
    preserve_attributes=False,
    smooth_normals=False,
    mode='FACES',
    target_faces={int(target_quads)},
)
if 'FINISHED' not in qres:
    raise RuntimeError(f"quadriflow_remesh returned {{qres}}")

sw1 = obj.modifiers.new("SW1", "SHRINKWRAP")
sw1.wrap_method = 'NEAREST_SURFACEPOINT'
sw1.target = ref
bpy.ops.object.modifier_apply(modifier=sw1.name)

sm2 = obj.modifiers.new("PostSmooth", "SMOOTH")
sm2.factor = {0.10 if preserve_sharp else 0.25}
sm2.iterations = 1
bpy.ops.object.modifier_apply(modifier=sm2.name)

sw2 = obj.modifiers.new("SW2", "SHRINKWRAP")
sw2.wrap_method = 'NEAREST_SURFACEPOINT'
sw2.target = ref
bpy.ops.object.modifier_apply(modifier=sw2.name)

bpy.context.view_layer.update()
obj.data.update()

verts = [[float(v.co.x * 1000.0), float(v.co.y * 1000.0), float(v.co.z * 1000.0)] for v in obj.data.vertices]
normals = [[float(v.normal.x), float(v.normal.y), float(v.normal.z)] for v in obj.data.vertices]
quads = [list(p.vertices) for p in obj.data.polygons if len(p.vertices) == 4]
non_quads = sum(1 for p in obj.data.polygons if len(p.vertices) != 4)

payload = {{
    "verts": verts,
    "normals": normals,
    "quads": quads,
    "non_quads": int(non_quads),
    "voxel_m": vox,
}}
with open({out_p!r}, "w", encoding="utf-8") as fh:
    json.dump(payload, fh)
"""
    rc, stdout, stderr = _run_blender_script(blender_exe, script, timeout_s=240)
    if rc != 0 or not out_json.exists():
        raise RuntimeError(f"Blender NURBS quad remesh failed (rc={rc}):\n{stderr}\n{stdout}")
    stats = json.loads(out_json.read_text(encoding="utf-8"))
    return {
        "quad_count": len(stats.get("quads", [])),
        "vert_count": len(stats.get("verts", [])),
        "non_quads": int(stats.get("non_quads", 0)),
        "voxel_mm": float(stats.get("voxel_m", 0.0) * 1000.0),
        "preserve_sharp": bool(preserve_sharp),
    }


def run_blender_qa_renders(
    blender_exe: str,
    raw_stl_mm: Path,
    opt_stl_mm: Path,
    out_dir: Path,
    crease_angle_deg: float = 28.0,
    resolution: int = 768,
    samples: int = 32,
) -> Dict[str, Path]:
    """Render aligned Clay & Class-A Zebra-stripe comparison views for Raw vs Optimized meshes."""
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_p = str(raw_stl_mm.resolve()).replace("\\", "/")
    opt_p = str(opt_stl_mm.resolve()).replace("\\", "/")
    out_p = str(out_dir.resolve()).replace("\\", "/")

    script = f"""
import math, os, bpy, bmesh
from mathutils import Vector

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.render.engine = 'CYCLES'

# Try GPU (OPTIX/CUDA), fallback cleanly to CPU
use_gpu = False
try:
    cprefs = bpy.context.preferences.addons['cycles'].preferences
    for dt in ('OPTIX', 'CUDA'):
        try:
            cprefs.compute_device_type = dt
            cprefs.get_devices()
            gpus = [d for d in cprefs.devices if d.type == dt]
            if gpus:
                for d in cprefs.devices:
                    d.use = (d.type == dt)
                sc.cycles.device = 'GPU'
                use_gpu = True
                break
        except Exception:
            pass
except Exception:
    pass
if not use_gpu:
    sc.cycles.device = 'CPU'

sc.cycles.samples = {int(samples)}
sc.cycles.use_denoising = True
sc.render.resolution_x = {int(resolution)}
sc.render.resolution_y = {int(resolution)}
sc.render.image_settings.file_format = 'PNG'
sc.view_settings.view_transform = 'AgX'
sc.view_settings.exposure = -0.35
try:
    sc.view_settings.look = 'AgX - Medium High Contrast'
except Exception:
    try:
        sc.view_settings.look = 'Medium High Contrast'
    except Exception:
        pass

# World lighting: clean soft studio without blowing out highlights
world = bpy.data.worlds.new("StudioWorld")
sc.world = world
world.use_nodes = True
bg = world.node_tree.nodes.get("Background")
bg.inputs["Color"].default_value = (0.86, 0.88, 0.91, 1.0)
bg.inputs["Strength"].default_value = 0.18

# Key + Fill + Rim lights
def add_area(name, loc, target, energy, size):
    ld = bpy.data.lights.new(name, type='AREA')
    ld.energy = energy
    ld.size = size
    lo = bpy.data.objects.new(name, ld)
    sc.collection.objects.link(lo)
    lo.location = loc
    direction = Vector(target) - Vector(loc)
    lo.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()
    return lo

# Materials: Studio Clay + Class-A Reflection Zebra Stripes
clay_mat = bpy.data.materials.new("QA_Clay")
clay_mat.use_nodes = True
c_bsdf = clay_mat.node_tree.nodes.get("Principled BSDF")
c_bsdf.inputs["Base Color"].default_value = (0.58, 0.60, 0.64, 1.0)
c_bsdf.inputs["Roughness"].default_value = 0.36
c_bsdf.inputs["Specular IOR Level"].default_value = 0.45

zebra_mat = bpy.data.materials.new("QA_Zebra")
zebra_mat.use_nodes = True
zt = zebra_mat.node_tree
zt.nodes.clear()
z_out = zt.nodes.new("ShaderNodeOutputMaterial")
z_emit = zt.nodes.new("ShaderNodeEmission")
z_texcoord = zt.nodes.new("ShaderNodeTexCoord")
z_sep = zt.nodes.new("ShaderNodeSeparateXYZ")
z_math_mul = zt.nodes.new("ShaderNodeMath")
z_math_mul.operation = 'MULTIPLY'
z_math_mul.inputs[1].default_value = 26.0
z_math_sin = zt.nodes.new("ShaderNodeMath")
z_math_sin.operation = 'SINE'
z_ramp = zt.nodes.new("ShaderNodeValToRGB")
z_ramp.color_ramp.elements[0].position = 0.45
z_ramp.color_ramp.elements[0].color = (0.04, 0.04, 0.05, 1.0)
z_ramp.color_ramp.elements[1].position = 0.55
z_ramp.color_ramp.elements[1].color = (0.96, 0.96, 0.97, 1.0)

# Mix reflection Z with slight angle factor so stripes sweep across all planes & curved A-surfaces
z_dot = zt.nodes.new("ShaderNodeVectorMath")
z_dot.operation = 'DOT_PRODUCT'
z_dot.inputs[1].default_value = (0.45, 0.35, 0.82)
zt.links.new(z_texcoord.outputs["Reflection"], z_dot.inputs[0])
zt.links.new(z_dot.outputs["Value"], z_math_mul.inputs[0])
zt.links.new(z_math_mul.outputs["Value"], z_math_sin.inputs[0])
# Map sin [-1, 1] -> [0, 1]
z_map = zt.nodes.new("ShaderNodeMapRange")
z_map.inputs["From Min"].default_value = -1.0
z_map.inputs["From Max"].default_value = 1.0
zt.links.new(z_math_sin.outputs["Value"], z_map.inputs["Value"])
zt.links.new(z_map.outputs["Result"], z_ramp.inputs["Fac"])
zt.links.new(z_ramp.outputs["Color"], z_emit.inputs["Color"])
zt.links.new(z_emit.outputs["Emission"], z_out.inputs["Surface"])

def prep_mesh(filepath, name, apply_sharp):
    bpy.ops.wm.stl_import(filepath=filepath, global_scale=0.001)
    o = bpy.context.selected_objects[0]
    o.name = name
    bpy.ops.object.select_all(action="DESELECT")
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bm = bmesh.new()
    bm.from_mesh(o.data)
    bm.edges.ensure_lookup_table()
    thresh = math.radians({float(crease_angle_deg)})
    for e in bm.edges:
        if apply_sharp and len(e.link_faces) == 2:
            e.smooth = (e.calc_face_angle(0.0) < thresh)
        else:
            e.smooth = True
    for f in bm.faces:
        f.smooth = True
    bm.to_mesh(o.data)
    bm.free()
    return o

raw_obj = prep_mesh({raw_p!r}, "Raw_Mesh", apply_sharp=False)
opt_obj = prep_mesh({opt_p!r}, "Opt_Mesh", apply_sharp=True)

# Shared bounding box from optimized mesh (canonical Z-up)
pts = [opt_obj.matrix_world @ Vector(c) for c in opt_obj.bound_box]
bmin = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
bmax = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
center = 0.5 * (bmin + bmax)
ext = bmax - bmin
radius = max(ext.length * 0.5, 0.05)

add_area("Key", center + Vector((-radius*2.2, -radius*2.4, radius*2.5)), center, energy=8.0 * (radius/0.15)**2, size=radius*1.8)
add_area("Fill", center + Vector((radius*2.6, -radius*1.6, radius*1.4)), center, energy=3.5 * (radius/0.15)**2, size=radius*2.5)
add_area("Rim", center + Vector((0.0, radius*2.8, radius*2.2)), center, energy=6.0 * (radius/0.15)**2, size=radius*1.6)

# Camera
cam_data = bpy.data.cameras.new("QACam")
cam_data.lens = 65.0
cam = bpy.data.objects.new("QACam", cam_data)
sc.collection.objects.link(cam)
sc.camera = cam

dist = radius * 3.1
views = {{
    "front34": (math.radians(-38), math.radians(24)),
    "rear34": (math.radians(142), math.radians(24)),
    "front": (math.radians(0), math.radians(8)),
    "side": (math.radians(90), math.radians(10)),
}}

def set_cam(az_rad, el_rad):
    # az=0 looks from -Y toward +Y
    x = dist * math.cos(el_rad) * math.sin(az_rad)
    y = -dist * math.cos(el_rad) * math.cos(az_rad)
    z = dist * math.sin(el_rad)
    loc = center + Vector((x, y, z))
    cam.location = loc
    cam.rotation_euler = (center - loc).to_track_quat('-Z', 'Y').to_euler()

for tag, obj in [("raw", raw_obj), ("opt", opt_obj)]:
    other = opt_obj if tag == "raw" else raw_obj
    obj.hide_render = False
    other.hide_render = True
    for mat_name, mat in [("clay", clay_mat), ("zebra", zebra_mat)]:
        obj.data.materials.clear()
        obj.data.materials.append(mat)
        for vname, (az, el) in views.items():
            set_cam(az, el)
            sc.render.filepath = os.path.join({out_p!r}, f"{{tag}}_{{mat_name}}_{{vname}}.png")
            bpy.ops.render.render(write_still=True)
"""
    rc, stdout, stderr = _run_blender_script(blender_exe, script, timeout_s=300)
    if rc != 0:
        raise RuntimeError(f"Blender QA renders failed (rc={rc}):\n{stderr}\n{stdout}")

    rendered: Dict[str, Path] = {}
    for p in out_dir.glob("*.png"):
        rendered[p.stem] = p
    return rendered
