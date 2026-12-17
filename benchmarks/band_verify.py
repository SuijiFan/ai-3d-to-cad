"""Independent checks on the protected features of the archived GLB examples."""
import json
from pathlib import Path

import numpy as np

from tripo_prod.patch_tool import digest, load_surface


def check(folder, source):
    audit = json.loads((folder/"audit.json").read_bytes())
    product = folder/"product.stl"
    if (not audit["passed"] or digest(source) != audit["plan"]["source_sha256"]
            or digest(product) != audit["sha256"]["product.stl"]):
        raise ValueError("unverified_input")
    mesh, _ = load_surface(source, audit["plan"]["size_mm"])
    # Reconstruct every original triangle in the exact Z-up STL coordinate order.
    x,y,z = mesh.vertices.T
    tri = np.stack([x,-z,y], axis=1).astype("<f4")[mesh.faces]
    data = np.memmap(product, dtype=[("normal","<3f4"), ("v","<9f4"),("attr","<u2")],
                     mode="r",offset=84)["v"].reshape(-1,3,3)
    if tri.shape != data.shape:
        raise ValueError("unexpected_triangle_count")
    if folder.name == "helmet":
        # Include the entire crown and every face intersecting the reserved height.
        masks = {"crown_including_ring": y >= 46}
    else:
        masks = {"groove": (z>0) & (abs(x)<=7) & (y>=-16) & (y<=-4),
                 "steps": (z>0) & (abs(x)<=25) & (y>=-4) & (y<=3)}
        if folder.name == "cat":
            masks["middle_belt"] = (y>=-16) & (y<=4)
    report = {}
    for name, mask in masks.items():
        selected = mask[mesh.faces].any(axis=1)
        if not selected.any() or not np.array_equal(tri[selected], data[selected]):
            raise ValueError(f"protected_feature_moved: {name}")
        report[name] = dict(faces_checked=int(selected.sum()), changed_coordinates=0)
    return dict(product_sha256=digest(product), regions=report)


if __name__ == "__main__":
    root = Path("benchmark_out/band")
    inputs = Path("benchmark_out/real_stress_v09/tripo_inputs")
    report = {}
    for name in ("helmet", "cat", "ridge"):
        src = json.loads((root/name/"audit.json").read_bytes())["source"]
        report[name] = check(root/name, inputs/src)
    (root/"protection.json").write_text(json.dumps(report,indent=2),encoding="utf8")
    print(json.dumps(report,indent=2))
