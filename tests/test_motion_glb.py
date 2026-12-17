"""Evaluate animated node transforms from the actual exported GLB bytes."""

import json
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import trimesh

from tripo_prod.design_plan import Mechanism
from tripo_prod.mechanism_motion import transforms
from tripo_prod.model_views import PART_COLORS
from tripo_prod.motion_glb import export_motion_glb


def _read(path):
    data = path.read_bytes()
    magic, version, size, count, kind = struct.unpack_from("<4sIII4s", data)
    assert (magic, version, size, kind) == (b"glTF", 2, len(data), b"JSON")
    doc = json.loads(data[20:20+count])
    size, kind = struct.unpack_from("<I4s", data, 20+count)
    assert kind == b"BIN\0" and size == len(data) - count - 28

    def accessor(index):
        a = doc["accessors"][index]
        view = doc["bufferViews"][a["bufferView"]]
        offset = 28 + count + view.get("byteOffset", 0) + a.get("byteOffset", 0)
        width = {"SCALAR": 1, "VEC3": 3, "VEC4": 4}[a["type"]]
        return np.frombuffer(data, "<f4", a["count"] * width, offset).reshape(-1, width)

    return doc, accessor


def _positions(doc, accessor, time):
    nodes = doc["nodes"]
    poses = np.repeat(np.eye(4)[None, :, :], len(nodes), axis=0)
    for i, node in enumerate(nodes):
        poses[i, :3, 3] = node.get("translation", [0, 0, 0])
    animation, points = doc["animations"][0], {}
    for channel in animation["channels"]:
        sampler = animation["samplers"][channel["sampler"]]
        times = accessor(sampler["input"]).ravel()
        values = accessor(sampler["output"])
        assert np.all(np.diff(times) > 0) and sampler.get("interpolation", "LINEAR") == "LINEAR"
        pose = poses[channel["target"]["node"]]
        if channel["target"]["path"] == "rotation":
            pose[:3, :3] = Slerp(times, Rotation.from_quat(values))(time).as_matrix()
        else:
            pose[:3, 3] = [np.interp(time, times, column) for column in values.T]

    def walk(i, parent):
        node = nodes[i]
        world = parent @ poses[i]
        attrs = doc["meshes"][node["mesh"]]["primitives"][0]["attributes"]
        points[node["name"]] = trimesh.transform_points(accessor(attrs["POSITION"]), world) * 1000
        for child in node.get("children", []):
            walk(child, world)

    for root in doc["scenes"][doc["scene"]]["nodes"]:
        walk(root, np.eye(4))
    return points


class MotionGlbTests(unittest.TestCase):
    def test_multilevel_mixed_joints_and_rotations_over_180_degrees(self):
        mech = Mechanism(joints=[
            dict(name="tool_mount", kind="fixed", parent="slide", child="tool"),
            dict(name="bend", kind="revolute", parent="upper", child="lower",
                 origin_mm=[-20, 15, 9], axis=[-2, 3, 1], limits=[-120, 30]),
            dict(name="reach", kind="prismatic", parent="lower", child="slide",
                 origin_mm=[14, 7, 2], axis=[1, 2, 0], limits=[-3, 8], guide_play_mm=0.2),
            dict(name="swing", kind="revolute", parent="frame", child="upper",
                 origin_mm=[-80, 4, 6], axis=[0, 0, 5], limits=[-450, 360]),
        ], waypoints=[dict(swing=320, reach=7, bend=-100), dict(swing=-410, reach=-2, bend=20)],
            clearance_mm=0.2)
        parts = {name: trimesh.creation.box([4, 7, 11]).apply_translation([i*34, 8, -9])
                 for i, name in enumerate(("lower", "frame", "slide", "tool", "upper"))}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "motion.glb"
            export_motion_glb(parts, mech, path)
            scene = trimesh.load_scene(path)
            self.assertEqual(set(scene.graph.nodes_geometry), set(parts))
            doc, accessor = _read(path)
        for i, name in enumerate(parts):
            self.assertEqual(doc["nodes"][i]["name"], name)
            material = doc["materials"][doc["meshes"][i]["primitives"][0]["material"]]
            rgb = np.asarray(material["pbrMetallicRoughness"]["baseColorFactor"][:3])
            srgb = np.where(rgb <= .0031308, rgb * 12.92, 1.055 * rgb ** (1/2.4) - .055)
            np.testing.assert_allclose(255 * srgb, PART_COLORS[i], atol=1e-4)
        joints = [j.model_dump() for j in mech.joints]
        poses = [dict(swing=0, reach=0, bend=0), *mech.waypoints]
        for time in (0, .2, .5, 1, 1.25, 1.75, 2, 2.1, 3.7, 4):
            step = min(time, 4 - time)
            q = {k: np.interp(step, [0, 1, 2], [p[k] for p in poses]) for k in poses[0]}
            expected = transforms(joints, q)
            actual = _positions(doc, accessor, time)
            for name, mesh in parts.items():
                world = trimesh.transform_points(mesh.vertices, expected[name])
                # A sharp edge may split one vertex into multiple normal groups.
                self.assertLess(cKDTree(world).query(actual[name])[0].max(), 0.0001)
                self.assertLess(cKDTree(actual[name]).query(world)[0].max(), 0.0001)
