"""Export a mechanism in its +Y-up inspection frame as a self-contained animated GLB."""

import json
import math
from pathlib import Path
import struct

import numpy as np
import trimesh

from .design_plan import Mechanism
from .mechanism_motion import transforms
from .model_views import PART_COLORS


def _timeline(mech):
    """One second per segment, with a shared clock and <180° rotation steps."""
    active = [j.name for j in mech.joints if j.kind != "fixed"]
    rotary = [j.name for j in mech.joints if j.kind == "revolute"]
    poses = [dict.fromkeys(active, 0.), *mech.waypoints]
    poses += poses[-2::-1]
    times = [0.]
    for i, (a, b) in enumerate(zip(poses, poses[1:])):
        turn = max((abs(b[k] - a[k]) for k in rotary), default=0.)
        # Dyadic sample times remain exact in the GLB's float32 clock.
        steps = 1 << (max(1, math.ceil(turn / 120)) - 1).bit_length()
        times.extend(i + s / steps for s in range(1, steps + 1))
    return times, {k: np.interp(times, np.arange(len(poses)), [p[k] for p in poses]) for k in active}


def export_motion_glb(meshes: dict[str, trimesh.Trimesh], mech: Mechanism, path: Path) -> None:
    """Animate links supplied in their common home pose, converting mm to metres."""
    joints = [j.model_dump() for j in mech.joints]
    if any(transforms(joints, pose).keys() != meshes.keys() for pose in mech.waypoints):
        raise ValueError("Expected exactly one mesh per mechanism link")
    times, tracks = _timeline(mech)
    data = bytearray()
    views, accessors = [], []

    def store(values, kind, target=None):
        # All payloads are tightly packed, little endian and four-byte aligned.
        index = target == 34963
        a = np.asarray(values, dtype="<u4" if index else "<f4")
        view = dict(buffer=0, byteOffset=len(data), byteLength=a.nbytes)
        if target:
            view["target"] = target
        desc = dict(bufferView=len(views), componentType=5125 if index else 5126,
                    count=len(a), type=kind)
        if not index:
            desc["min"] = np.atleast_1d(a.min(axis=0)).tolist()
            desc["max"] = np.atleast_1d(a.max(axis=0)).tolist()
        data.extend(a.tobytes())
        views.append(view)
        accessors.append(desc)
        return len(accessors) - 1

    clock = store(times, "SCALAR")
    ids = {name: i for i, name in enumerate(meshes)}
    by_child = {j.child: j for j in mech.joints}
    origins = {k: np.asarray(by_child[k].origin_mm) if k in by_child else np.zeros(3) for k in meshes}
    nodes = [dict(name=k, mesh=i) for k, i in ids.items()]
    geometry, materials, channels, samplers = [], [], [], []
    for i, (name, mesh) in enumerate(meshes.items()):
        # Rebase each link at its own joint. At home the offsets telescope back
        # to the input vertices, even for a fixed child of a rotating link.
        visual = trimesh.graph.smooth_shade(mesh, facet_minarea=None)
        vertices = (visual.vertices - origins[name]) / 1000
        attrs = dict(POSITION=store(vertices, "VEC3", 34962),
                     NORMAL=store(visual.vertex_normals, "VEC3", 34962))
        indices = store(visual.faces.ravel(), "SCALAR", 34963)
        geometry.append(dict(name=name, primitives=[dict(attributes=attrs, indices=indices, material=i)]))
        rgb = np.asarray(PART_COLORS[i % len(PART_COLORS)]) / 255
        linear = np.where(rgb <= .04045, rgb / 12.92, ((rgb + .055) / 1.055) ** 2.4)
        pbr = dict(baseColorFactor=[*linear.tolist(), 1.], metallicFactor=0., roughnessFactor=.62)
        materials.append(dict(name=name, pbrMetallicRoughness=pbr))

    for j in mech.joints:
        child = ids[j.child]
        nodes[ids[j.parent]].setdefault("children", []).append(child)
        offset = (origins[j.child] - origins[j.parent]) / 1000
        nodes[child]["translation"] = offset.tolist()
        if j.kind == "fixed":
            continue
        axis = np.asarray(j.axis) / np.linalg.norm(j.axis)
        q = tracks[j.name]
        if j.kind == "revolute":
            angle = np.deg2rad(q) / 2
            xyzw = np.column_stack([np.outer(np.sin(angle), axis), np.cos(angle)])
            field, output = "rotation", store(xyzw, "VEC4")
        else:
            field, output = "translation", store(offset + np.outer(q, axis) / 1000, "VEC3")
        channels.append(dict(sampler=len(samplers), target=dict(node=child, path=field)))
        samplers.append(dict(input=clock, output=output, interpolation="LINEAR"))

    roots = [i for k, i in ids.items() if k not in by_child]
    doc = dict(asset=dict(version="2.0"), scene=0, scenes=[dict(nodes=roots)], nodes=nodes,
               meshes=geometry, materials=materials, accessors=accessors, bufferViews=views,
               buffers=[dict(byteLength=len(data))],
               animations=[dict(name="Motion", channels=channels, samplers=samplers)])
    header = json.dumps(doc, separators=(",", ":"), allow_nan=False).encode()
    header += b" " * (-len(header) % 4)
    with Path(path).open("wb") as out:
        out.write(struct.pack("<4sIII4s", b"glTF", 2, 28 + len(header) + len(data), len(header), b"JSON"))
        out.write(header)
        out.write(struct.pack("<I4s", len(data), b"BIN\0"))
        out.write(data)
