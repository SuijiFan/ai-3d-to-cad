"""Build the offline review from the archived feature trials."""
from pathlib import Path
import base64
import io
import json

import numpy as np
import trimesh
from matplotlib.colors import LinearSegmentedColormap
from PIL import Image

from tripo_prod.feature_fit import residual
from tripo_prod.patch_tool import digest


ROOT = Path("benchmark_out/feature")


def encoded(a):
    return base64.b64encode(a).decode("ascii")


def mesh_data(path):
    mesh = trimesh.load_mesh(path).simplify_quadric_decimation(face_count=90000)
    center = mesh.bounds.mean(axis=0)
    scale = float(max(mesh.extents)/2)
    vertices = np.rint((mesh.vertices-center)*32767/scale).astype("<i2")
    normals = np.rint(mesh.vertex_normals*127).astype("i1")
    return dict(v=encoded(vertices.tobytes()), n=encoded(normals.tobytes()),
                i=encoded(mesh.faces.astype("<u4").tobytes()), c=center.tolist(), s=scale)


def field_data(folder, band):
    g = np.load(folder/band["field"])
    mask, core = g["locked"], g["core"]
    cells = mask[:,:-1] | mask[:,1:]
    fixed = cells | np.roll(cells,-1,axis=0)
    colors = LinearSegmentedColormap.from_list("signed",
              ["#0e3379","#3489b0","#d9ece9","#fafbf9","#deb6d8","#9d4071","#6d1739"])
    maps = []
    for phase in ("before","after"):
        d = residual(g[phase], band["review"]["pitch_mm"], 1.5)
        rms = float(np.sqrt(np.mean(d[core]**2)))
        if abs(rms-band["review"]["ripple_"+phase+"_mm"])>1e-10:
            raise ValueError("review_rms_mismatch")
        pixels = colors(.5+.5*d/.018,bytes=True)[:,:,:3].copy()
        pixels[~core] = [201,212,212]
        pixels[fixed] = [247,177,84]
        buf = io.BytesIO()
        Image.fromarray(pixels[:,::-1].transpose(1,0,2)).save(buf,format="PNG")
        maps.append("data:image/png;base64,"+encoded(buf.getvalue()))
    texture = np.where(fixed,255,np.where(core,140,0)).T.astype("uint8")
    return dict(maps=maps, tex=encoded(texture.tobytes()), size=list(fixed.shape),
                z=[float(g["z"][0]),float(g["z"][-1])])


def build():
    samples = []
    checks = json.loads((ROOT/"protection.json").read_bytes())
    for key, name in [("diffuser","香薰机"), ("cat","不倒翁"), ("helmet","头盔")]:
        folder = ROOT/key
        record = json.loads((folder/"audit.json").read_bytes())
        band, = record["bands"]
        for fname, sha in record["sha256"].items():
            if digest(folder/fname)!=sha:
                raise ValueError("unverified_output")
        row = dict(key=key,label=name,mesh=mesh_data(folder/"product.stl"),band=band,
                   grid=field_data(folder,band),faces=record["topology"]["faces"])
        if key in checks:
            proof = folder/"proof"
            report = json.loads((proof/"audit.json").read_bytes())
            sample = proof/"parts/sample.stl"
            if (report["product_sha256"] != record["sha256"]["product.stl"]
                    or checks[key]["product_sha256"] != report["product_sha256"]
                    or not checks[key]["passed"] or digest(sample)!=report["sha256"]["parts/sample.stl"]):
                raise ValueError("unverified_sample")
            plate = json.loads((proof/"print/slicing.json").read_bytes())
            row.update(proof=mesh_data(sample),plate=plate["plates"]["sample"],
                       checked=sum(r["faces_checked"] for r in checks[key]["regions"].values()))
        samples.append(row)
    template = Path(__file__).with_suffix(".html").read_text("utf8")
    data = json.dumps(samples,ensure_ascii=False,allow_nan=False,separators=(",",":"))
    (ROOT/"自动特征保护复核.html").write_text(template.replace("DATA_HERE",data),encoding="utf8")


if __name__ == "__main__":
    build()
