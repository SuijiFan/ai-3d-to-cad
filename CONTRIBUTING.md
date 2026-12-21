# Contributing | 贡献指南

[English guide](README.md) · [简体中文指南](README_CN.md) · [CI](.github/workflows/ci.yml)

## Development setup | 开发环境

Use a fresh virtual environment. CI runs on Ubuntu 24.04 with Python 3.12. Install the design extra for plan validation and the local MCP server. For editable development, replace the install command with `python -m pip install -e ".[design]"`.

在全新虚拟环境中执行下列命令。CI 使用 Ubuntu 24.04 和 Python 3.12。`design` 包含计划校验和本地 MCP 服务依赖。开发时可改用 `python -m pip install -e ".[design]"`。

```bash
git clone https://github.com/SuijiFan/ai-3d-to-cad.git
cd ai-3d-to-cad
python -m pip install ".[design]"
python -m pip check
```

## Offline checks | 离线验证

Run these commands from the repository root after installation. CI also checks the installed commands from outside the checkout. Tests create their own geometry and use a local MCP subprocess. They need no credentials, private models, Blender, or Bambu Studio.

安装后从仓库根目录运行。CI 会在仓库外核对安装后的命令入口。测试自行生成几何模型，通过本地子进程验证 MCP，无需密钥、私有样件、Blender 或拓竹切片软件。

```bash
ai-3d-to-cad --version
python -c "import importlib.metadata, tripo_prod; assert importlib.metadata.version('ai-3d-to-cad') == tripo_prod.__version__"
ai-3d-to-cad --help
tripo-design --help
python -m unittest -v tests.test_skin_fit tests.test_band_challenge tests.test_feature_challenge tests.test_feature_tool
python -m unittest -v tests.test_multiview_tool tests.test_multiview_challenge
python -m unittest -v tests.test_design_studio tests.test_design_repair tests.test_mechanism
python -m tests.test_design_mcp
python -m unittest tests.test_contact_repair tests.test_fold_rebuild tests.test_wall_repair
python -m unittest tests.test_step_pull tests.test_shop_review tests.test_service_joint tests.test_panel_rebuild
python -m unittest tests.test_pattern_fit tests.test_lip_stops tests.test_joint_coupon tests.test_register_cover
python -m benchmarks.cover_demo runs/cover
python -m benchmarks.joint_coupon runs/cover/registered runs/corner
python -m tests.test_product_dfm_flags
python -m tests.test_factory_dfm
python -m benchmarks.panel_challenge
python -m benchmarks.band_challenge
python -m benchmarks.feature_challenge
python -m benchmarks.multiview_challenge
```

The [CI workflow](.github/workflows/ci.yml) builds a source archive and wheel and runs a wider test set. Use [STEP process review](docs/FACTORY_REVIEW_EN.md) for the manufacturing commands. Keep supplier packages, STEP inputs and drawing outputs local.

[CI 配置](.github/workflows/ci.yml)列出了更完整的测试集，并从源码包构建 wheel。制造评审命令见[工厂评审](docs/FACTORY_REVIEW.md)。供应商资料包、输入 STEP 和输出图纸保留在本地。

The first three benchmarks compare their code and inputs against tracked manifests. Preserve LF line endings for `benchmarks/*_challenge.py`. Investigate checksum failures before changing fixtures. The fourth benchmark generates a hollow enclosure, then checks its exported STL against known geometry. See [surface repair](docs/SURFACE_REPAIR.md) and [AI-assisted part design](docs/AI_DESIGN.md) for scope and limitations.

前三组基准会核对脚本和输入的冻结清单。请保留 `benchmarks/*_challenge.py` 的 LF 行尾，散列异常时先查明原因。第四组基准生成带内腔的壳体，用已知几何复核导出的 STL。适用范围见[表面修复](docs/SURFACE_REPAIR.md)和 [AI 分件](docs/AI_DESIGN.md)。

## Optional integrations | 可选集成

- Blender uses `TRIPO_BLENDER_EXE` or `BLENDER_EXE`. 可设置 Blender 可执行文件路径。
- Bambu Studio uses `TRIPO_BAMBU_EXE` or `BAMBU_STUDIO_EXE` and `TRIPO_BBL_PROFILE_DIR`. 可指定拓竹切片程序和配置目录。
- The bundled Tripo CLI supports `TRIPO_V35_CLI` as an override. Only supply `TRIPO_API_KEY` for live cloud tasks. 内置 Tripo 命令行可替换，仅在实际调用云服务时提供密钥。

## Pull requests | 提交规范

- Include a reproducible case, expected behavior and measured results. Add a failing case for invalid geometry or unsafe plans. 附上复现步骤、预期和实测结果，覆盖无效几何或不合格计划。
- Keep paths portable. Use `pathlib.Path`, environment variables or tool discovery. 避免写入个人路径。
- Keep cloud tests offline with mocks or `--dry-run`. Exclude secrets, task ledgers, private meshes and manufacturing files. 云端测试仅用模拟或预演，禁止提交密钥、任务账本、私有模型和制造文件。
