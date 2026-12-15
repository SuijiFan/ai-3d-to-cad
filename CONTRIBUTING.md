# Contributing | 贡献指南

[English](README.md) | [简体中文](README_CN.md)

We welcome bug reports, DFM/3D-printing enhancements, CAD backend adapters, and test coverage improvements!

---

## English

### 1. Development Setup

```bash
git clone https://github.com/SuijiFan/tripo-prod-optimizer.git
cd tripo-prod-optimizer
pip install -e .
```

Optional local tools & environment overrides:
- **Blender (4.2–5.3+)**: auto-discovered on Windows/macOS/Linux, or set `TRIPO_BLENDER_EXE` / `BLENDER_EXE`.
- **Bambu Studio CLI**: auto-discovered or set `TRIPO_BAMBU_EXE` / `BAMBU_STUDIO_EXE` and `TRIPO_BBL_PROFILE_DIR`.
- **Tripo v3 API CLI**: bundled at `tripo_prod/tripo_v35.py` (override via `TRIPO_V35_CLI`). Pass `TRIPO_API_KEY` via environment variable when running live cloud tasks.

### 2. Running the Offline Regression Suite

All 5 test suites run offline (`--dry-run` / mocks for Tripo v3 endpoints; real local OpenCascade, manifold3d, Blender & Bambu Studio when installed):

```bash
python -u tests/test_tripo_v35_cli.py
python -u tests/test_tripo_v35_adaptation.py
python -u tests/test_pipeline_stages.py
python -u tests/test_print_and_assembly.py
python -u tests/test_factory_dfm.py
```

### 3. Security & Contribution Rules
- **Never commit secrets or private artifacts**: Do not commit `.env`, `api_key.enc`, plaintext `tsk_*` tokens, `*.task.json`, or large user `.glb`/`.stl`/`.gcode.3mf` binaries. Keep cloud tests strictly offline (`--dry-run` or `unittest.mock`).
- **Keep paths portable**: Use `pathlib.Path`, env vars, or auto-discovery helpers instead of personal drive or username paths.
- **Verify geometry honestly**: Include deterministic checks (`is_watertight`, `max_collision_mm3`, B-Rep `BRepCheck_Analyzer`, or Cycles bake verification) for new geometry features.

---

## 简体中文

### 1. 本地开发环境搭建

```bash
git clone https://github.com/SuijiFan/tripo-prod-optimizer.git
cd tripo-prod-optimizer
pip install -e .
```

可选外部工具与环境变量覆盖：
- **Blender（4.2–5.3+）**：支持 Windows/macOS/Linux 自动探测，也可通过 `TRIPO_BLENDER_EXE` / `BLENDER_EXE` 指定路径。
- **拓竹切片命令行（Bambu Studio）**：支持自动探测，也可设置 `TRIPO_BAMBU_EXE` / `BAMBU_STUDIO_EXE` 与 `TRIPO_BBL_PROFILE_DIR`。
- **Tripo v3 无头 CLI**：已内置为 `tripo_prod/tripo_v35.py`（可用 `TRIPO_V35_CLI` 覆盖）。仅在真实提交云端任务时通过环境变量传入 `TRIPO_API_KEY`。

### 2. 运行离线回归测试套件

全部 5 个测试套件均可离线执行（云端接口使用 `--dry-run` 与本地 mock，几何/STEP/烘焙与切片使用本地 OpenCascade、manifold3d、Blender 与 Bambu Studio）：

```bash
python -u tests/test_tripo_v35_cli.py
python -u tests/test_tripo_v35_adaptation.py
python -u tests/test_pipeline_stages.py
python -u tests/test_print_and_assembly.py
python -u tests/test_factory_dfm.py
```

### 3. 安全与 PR 规范
- **严禁提交密钥与私有资产**：禁止提交 `.env`、`api_key.enc`、明文 `tsk_*` 密钥、`*.task.json` 账本及大体积用户模型/G-code 文件；云端测试必须保持离线 mock 或 `--dry-run`。
- **保持跨平台路径通用性**：新增工具路径发现统一使用环境变量或 `pathlib.Path` 自动探测，禁止硬编码本机盘符或个人用户名目录。
- **附上几何定量验证**：任何网格、CAD、装配或注塑特性改动，请同步补充可复现的单测断言（水密性、`0.0 mm³` 零干涉、`BRepCheck_Analyzer` 或 Cycles 烘焙校验）。
