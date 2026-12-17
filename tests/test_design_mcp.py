"""Exercise the MCP transport, sandbox and PNG responses using a real stdio client."""

import asyncio
import base64
import hashlib
import json
from pathlib import Path
import struct
import sys
import tempfile

from PIL import Image
import trimesh


async def _check(root):
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client

    sample = trimesh.creation.box([50, 30, 10])
    sample.export(root / "sample.stl")
    sample.export(root / "sample.glb")
    doc = b'{"asset":{"version":"2.0"},"buffers":[{"uri":"../outside.bin"}]}'
    doc += b" " * (-len(doc) % 4)
    header = struct.pack("<4sIII4s", b"glTF", 2, 20+len(doc), len(doc), b"JSON")
    (root / "linked.glb").write_bytes(header + doc)
    old = root / "existing"
    old.mkdir()
    image = old / "views.png"
    Image.new("RGB", (8, 8), "teal").save(image)
    original = image.read_bytes()
    params = StdioServerParameters(
        command=sys.executable, args=["-B", "-m", "tripo_prod.design_mcp", str(root)],
        cwd=Path(__file__).resolve().parents[1],
    )
    async with stdio_client(params) as (read, write), ClientSession(read, write) as client:
        await client.initialize()
        names = {t.name for t in (await client.list_tools()).tools}
        assert names == {"inspect_model", "get_plan_schema", "probe", "render_section", "execute_plan",
                         "view_image", "compare_designs", "get_drive_catalog", "review_drive", "repair_plan"}
        assert "explore_forms" in {p.name for p in (await client.list_prompts()).prompts}
        result = await client.call_tool("view_image", {"folder": "existing"})
        assert not result.is_error and result.content[0].mime_type == "image/png"
        assert base64.b64decode(result.content[0].data) == original
        for source, out in (
            ("linked.glb", "rejected"), ("existing/views.png", "rejected"),
            ("existing/../sample.stl", "rejected"), (str(root / "sample.stl"), "rejected"),
            ("sample.glb", "existing"), ("sample.stl", "existing/../rejected"),
            ("sample.stl", str(root / "rejected")), ("sample.stl", "sample.glb"),
        ):
            result = await client.call_tool("inspect_model", {
                "source": source, "out": out, "front": [0, 0, 1], "right": [1, 0, 0],
            })
            assert result.is_error, (source, out)
        assert not (root / "rejected").exists() and image.read_bytes() == original

        async def call(tool, **args):
            response = await client.call_tool(tool, args)
            assert not response.is_error, response.content
            # MCP 2.2 sends bare dictionaries as JSON text and wraps lists as structured results.
            if response.structured_content is not None:
                return response.structured_content
            return json.loads(response.content[0].text)

        catalog = await call("get_drive_catalog")
        assert catalog["servos"]["XL330-M077-T"]["stall_nm"] == .215
        assert catalog["propulsion"]["thrust_gf"][-1] == 121.9
        info = await call("inspect_model", source="sample.glb", out="inspection",
                          front=[0, 0, 1], right=[1, 0, 0], units="mm")
        assert info["extents_mm"] == [50, 30, 10]
        assert info == json.loads((root / "inspection/inspection.json").read_text(encoding="utf-8"))
        rows = await call("probe", folder="inspection", xy_mm=[[1, 2], [30, 0]])
        inside, outside = rows["result"]
        assert [hit["z_mm"] for hit in inside["hits"]] == [5, -5] and not outside["hits"]
        await call("render_section", folder="inspection", out="slice", axis="y", offset_mm=1)
        assert "mesh_sha256" in (await call("get_plan_schema"))["required"]
        plan = {
            "mesh_sha256": info["mesh_sha256"], "title": "Two-piece study", "use_case": "Review",
            "process": "display", "material": "PLA", "assumptions": [], "keepouts": [],
            "protected": [{"name": "face", "owner": "front", "min_mm": [-5, -5, 2], "max_mm": [5, 5, 5]}],
            "operations": [{"op": "parting", "part": "body", "positive": "front", "negative": "rear", "z_mm": 0}],
            "removals": [{"part": "front", "direction": [0, 0, 1], "distance_mm": 10, "step_mm": 1}],
        }
        audit = await call("execute_plan", folder="inspection", plan=plan, out="design")
        assert audit["passed"] and audit["protected"][0]["passed"] and audit["stl_readback"]["passed"], audit
        assert audit == json.loads((root / "design/audit.json").read_text(encoding="utf-8"))
        for name in ("parts/front.stl", "parts/rear.stl", "assembled.glb", "exploded.glb", "views.png", "section.png"):
            assert hashlib.sha256((root / "design" / name).read_bytes()).hexdigest() == audit["sha256"][name]
        for folder, name in [("inspection", "views.png"), ("slice", "section.png"), ("design", "views.png")]:
            result = await client.call_tool("view_image", {"folder": folder, "name": name})
            assert not result.is_error and result.content[0].mime_type == "image/png"
            assert base64.b64decode(result.content[0].data) == (root / folder / name).read_bytes()

        stale = await call("execute_plan", folder="inspection", plan={**plan, "mesh_sha256": "0"*64}, out="stale")
        assert not stale["passed"] and stale["stage"] == "inspection" and "different mesh" in stale["error"]
        stopped = await call("repair_plan", folder="inspection", plan={**plan,"mesh_sha256":"0"*64},
                             policy={"attempts":2}, out="stopped")
        assert stopped["accepted"] is None and len(stopped["trials"]) == 1
        assert not (root/"stopped/trial_00/parts").exists()
        invalid = await client.call_tool("repair_plan", {
            "folder":"inspection","plan":plan,"policy":{"attempts":17},"out":"unsafe"})
        assert invalid.is_error and not (root/"unsafe").exists()
        assert stale == json.loads((root / "stale/audit.json").read_text(encoding="utf-8"))
        assert not (root / "stale/parts").exists()


def test_design_mcp_stdio():
    with tempfile.TemporaryDirectory() as folder:
        asyncio.run(_check(Path(folder)))


if __name__ == "__main__":
    test_design_mcp_stdio()
    print("PASS design MCP stdio")
