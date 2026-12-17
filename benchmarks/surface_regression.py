"""Run the standard mesh path using the archived stress input, scale and options."""
from pathlib import Path
import gc
import hashlib
import json
import sys

import trimesh
import numpy as np

from tripo_prod.pipeline import OptimizationConfig, optimize_tripo_model
from tripo_prod.diagnostics import compute_normal_noise_index


def run(key):
    root = Path("benchmark_out/real_stress_v11")
    out = Path("benchmark_out/resurface/mesh") / key
    source = next((root / 'tripo_inputs').glob(key + '_*.glb'))
    old = root / 'stress_runs_v11_after' / source.stem / 'track_a_optimize'
    ref = json.loads((old / 'report.json').read_bytes())
    cfg = OptimizationConfig(**ref['config'])
    cfg.exports = ('stl',)
    cfg.use_blender = False
    result = optimize_tripo_model(source, out, config=cfg, preset=ref['preset'])
    new = result.report
    path = out / (source.stem + '_mfg.stl')
    mesh = trimesh.load_mesh(path)
    original = trimesh.load_mesh(old / path.name)
    before, after = [compute_normal_noise_index(m, cfg.crease_angle_deg)['nni_deg_rms']
                     for m in (original, mesh)]
    audit = dict(source=source.name, source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                 output_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                 original_faces=ref['stage0_raw'].get('n_faces'), mesh_faces=len(mesh.faces),
                 watertight=mesh.is_watertight, volume=mesh.is_volume, bodies=mesh.body_count,
                 euler=mesh.euler_number, old_euler=original.euler_number, old_bodies=original.body_count,
                 extents_mm=mesh.extents.tolist(), old_extents_mm=original.extents.tolist(),
                 old_nni=before, denoised_nni=new['stage3_denoising']['nni_deg_rms_after'],
                 final_nni=after, projected_nni=new['stage4_primitives']['final_nni_deg_rms'],
                 guard=new['stage4_primitives']['surface_guard'])
    audit['passed'] = bool(mesh.is_volume and mesh.euler_number == original.euler_number
                           and mesh.body_count == original.body_count and after <= before
                           and audit['projected_nni'] <= audit['denoised_nni'] + 1e-5
                           and np.max(abs(mesh.extents - original.extents)) < 0.2)
    print(key, audit, flush=True)
    (out / 'geometry.json').write_text(json.dumps(audit, indent=2), encoding='utf8')
    return audit['passed']


if __name__ == '__main__':
    passed = True
    for key in (sys.argv[1:] or ['10', '13', '12', '16']):
        passed &= run(key)
        gc.collect()
    raise SystemExit(0 if passed else 1)
