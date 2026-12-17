"""Blind height-field recovery on fixed analytic surfaces. Run from the project root."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import BSpline, RegularGridInterpolator


OUT = Path("benchmark_out/panel/challenge")
LIMITS = dict(max_move_mm=.45, min_rms_drop=.60, damaged_peak_mm=.16, intact_peak_mm=.05)
SIZES = {"双曲率穹顶": (96, 72), "鞍形握持面": (84, 64), "非对称肩部": (112, 76),
         "缓弧起伏": (104, 56), "弯曲窄槽": (80, 60), "斜向台阶": (88, 64)}


def shape(name, u, v):
    x, y = 2*u[:, None]-1, 2*v[None, :]-1
    if name == "双曲率穹顶":
        return 40*(np.sqrt(1-.25*x*x-.18*y*y)-1)
    if name == "鞍形握持面":
        return 5.6*x*x-3.8*y*y+1.3*x*y+.5*np.sin(2.6*x+.8*y)
    if name == "非对称肩部":
        return 4.7*np.tanh(1.9*x+.45*y+.24*y*y)-2.1*y*y+.8*x*y
    if name == "缓弧起伏":
        return .9*np.sin(3.9*x+1.1*y)*np.cos(1.5*y)-1.6*x*x+.3*y
    if name == "弯曲窄槽":
        return 2.7*x*x+1.2*y*y-1.2*np.exp(-.5*((40*x-5.2*y*y+2)/.55)**2)
    if name == "斜向台阶":
        return 1.4*x*y+.66*np.tanh((44*x-11*y+1)/.35)
    raise KeyError(name)


def fixtures():
    for i, (name, (w, h)) in enumerate(SIZES.items()):
        u, v = (np.linspace(0, 1, round(a/.4)+1) for a in (w, h))
        z = shape(name, u, v)
        if name in ("弯曲窄槽", "斜向台阶"):
            yield name, "特征保护", u, v, z
            continue
        x, y = w*u[:, None], h*v[None, :]
        rng = np.random.default_rng(918337+i)
        noise = .104*np.sin(2*np.pi*(x/(6.4+.7*i)+y/14)+i)
        noise += .064*np.cos(2*np.pi*(y/(4.8+.5*i)-x/23)+.42*i)
        noise += rng.normal(0, .019, z.shape)
        noise.ravel()[rng.choice(z.size, z.size//380, replace=False)] += rng.choice(
            [-.165, .165], z.size//380)
        yield name, "整面受损", u, v, z+noise
        yield name, "无损对照", u, v, z


def sample_matrix(knots, count, t):
    k = np.asarray(knots, dtype=float)
    if (k.shape != (count+4,) or count < 4 or not np.isfinite(k).all()
            or np.any(k[:4] != 0) or np.any(k[-4:] != 1) or np.any(np.diff(k[3:-3]) <= 0)):
        raise AssertionError("Expected clamped cubic knots with simple internal knots")
    return BSpline.design_matrix(t, k, 3)


def errors(delta):
    d = np.abs(delta)
    return dict(rms_mm=float(np.mean(d*d)**.5), peak_mm=float(d.max()),
                edge_peak_mm=float(max(d[[0, -1]].max(), d[:, [0, -1]].max())))


def evaluate(name, case, u, v, z, fit):
    # No interior evaluation point coincides with a supplied grid node.
    a, b = (np.r_[0., (s[1:]+s[:-1])/2, 1.] for s in (u, v))
    target = shape(name, a, b)
    raw = RegularGridInterpolator((u, v), z)((a[:, None], b[None, :]))
    initial = errors(raw-target)
    row = dict(surface=name, case=case, size_mm=SIZES[name], grid=z.shape, before=initial)
    try:
        poles, ku, kv, _ = fit(z.copy(), *SIZES[name], LIMITS["max_move_mm"])
    except ValueError as exc:
        return dict(row, rejected=True, reason=str(exc), passed=case == "特征保护")

    p = np.asarray(poles, dtype=float)
    if p.ndim != 2 or not np.isfinite(p).all():
        raise AssertionError("Invalid height controls")

    def sample(s, t):
        return sample_matrix(ku, len(p), s) @ p @ sample_matrix(kv, p.shape[1], t).T

    move = float(np.max(np.abs(sample(u, v)-z)))
    final = errors(sample(a, b)-target)
    ok = move <= LIMITS["max_move_mm"]+1e-8
    if case == "整面受损":
        row["rms_drop"] = 1-final["rms_mm"]/initial["rms_mm"]
        ok &= row["rms_drop"] >= LIMITS["min_rms_drop"]
        ok &= final["peak_mm"] <= LIMITS["damaged_peak_mm"] and final["peak_mm"] < initial["peak_mm"]
    else:
        ok &= final["peak_mm"] <= LIMITS["intact_peak_mm"]
    return dict(row, after=final, max_move_mm=move, controls=p.shape, rejected=False, passed=ok)


def markdown(rows):
    lines = ["# 整片曲面独立复测", "",
             "输入为间距 0.4 mm 的解析高度场。拟合器只收到当前样本、宽高和 0.45 mm 的最大位移预算。"
             "受损样本叠加两组斜向波纹、随机噪声和稀疏异常点。", "",
             "复测在所有网格单元中心以及四条外边的中点和四角进行。原始输入用双线性插值，"
             "重建面用返回的三次 B 样条控制点直接求值，两者都与解析原形比较。偏差均沿高度方向，单位 mm。", "",
             "受损面 RMS 至少下降 60%，峰值同时下降且不高于 0.16 mm。无损对照必须返回曲面，"
             "峰值不超过 0.05 mm。槽和台阶允许拒绝，接受时也须满足 0.05 mm。"
             "所有返回的曲面还须在原采样点满足位移预算。", "",
             "|原形|情形|原 RMS|重建 RMS|原峰值|重建峰值|重建边界峰值|最大移动|判定|",
             "|---|---|---:|---:|---:|---:|---:|---:|---|"]
    for r in rows:
        def mm(data, key):
            return f"{data[key]:.4f}" if key in data else "—"
        a, b = r["before"], r.get("after", {})
        status = "通过" if r["passed"] else "未通过"
        if r["rejected"]:
            status += "（拒绝输出）"
        fields = [r["surface"], r["case"], mm(a,"rms_mm"), mm(b,"rms_mm"), mm(a,"peak_mm"),
                  mm(b,"peak_mm"), mm(b,"edge_peak_mm"), mm(r,"max_move_mm"), status]
        lines.append("|"+"|".join(fields)+"|")
    lines += ["", "保护性拒绝只表示保留输入。此测试不衡量真实网格选区、STEP 导出、接缝连续性或实体加工公差。"]
    return "\n".join(lines)+"\n"


def run(freeze=False):
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = OUT/"fixtures.json"
    # Hash nanometre-quantized inputs to avoid platform-specific low bits in libm.
    inputs = {name+" / "+case:hashlib.sha256(np.rint(z*1e6).astype("<i8").tobytes()).hexdigest()
              for name, case, _, _, z in fixtures()}
    spec = dict(script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                limits=LIMITS, input_hash_units="signed int64 le, nm", inputs=inputs)
    if freeze:
        with manifest.open("x", encoding="utf8") as f:
            json.dump(spec, f, indent=2, ensure_ascii=False)
        return True
    if spec != json.loads(manifest.read_bytes()):
        raise ValueError("Challenge script, limits or fixture arrays changed")
    from tripo_prod import skin_fit
    rows = [evaluate(*item, skin_fit.fit_skin) for item in fixtures()]
    report = dict(**spec, fit_sha256=hashlib.sha256(Path(skin_fit.__file__).read_bytes()).hexdigest(),
                  trials=rows, passed=all(r["passed"] for r in rows))
    (OUT/"report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf8")
    (OUT/"report.md").write_text(markdown(rows), encoding="utf8")
    print(sum(r["passed"] for r in rows), "/", len(rows))
    return report["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze", action="store_true", help="Create the fixed input manifest once")
    raise SystemExit(0 if run(parser.parse_args().freeze) else 1)
