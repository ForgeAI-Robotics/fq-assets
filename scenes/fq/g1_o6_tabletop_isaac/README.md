# G1/O6 可乐入篮 — Isaac Sim 场景资产

已组装的 G1 + O6 双手、三台 D435i、白色圆桌、可乐和篮子。包含修正版腕部支架与法兰、手部四凸台装配、顶部相机居中、官方名义光学坐标，以及 G1/O6/D435i 的分区材质。

这是 **Isaac Sim 5.1 静态资产检查场景**。可以加载、切换相机及导出图像；不包含抓放控制策略、轨迹回放器或 Isaac Lab 训练环境。光学外参采用官方名义值，材质参考官方图片和用户真机照片；没有宣称逐台实测标定或抓取任务通过。

![场景全景](generated/isaac_overview.png)

## 获取完整文件

本目录是完整快照，包含自己的源网格、贴图、派生 USD 和覆盖配置，不需要桌面原工程。大型文件使用 Git LFS；GitHub 自动生成的源码 ZIP 可能只有指针文件。

```bash
git lfs install
git clone --single-branch --branch codex/g1-o6-isaac-20261201 \
  https://github.com/shuobao214/fq-assets.git
cd fq-assets
# 当前为提交到 ForgeAI-Robotics/fq-assets 的 PR 分支。
git lfs pull --include="scenes/fq/g1_o6_tabletop_isaac/**"
cd scenes/fq/g1_o6_tabletop_isaac
python3 verify_package.py --extract
```

## 打开场景

使用已安装 Isaac Sim 5.1 的 Python 环境。默认调用当前环境的 `python3`，也可设置 `ISAAC_PYTHON` 指向该环境的解释器：

```bash
export ISAAC_PYTHON=/path/to/isaacsim/environment/bin/python
bash open_isaac.sh
bash open_isaac.sh --camera head
bash open_isaac.sh --camera optics_left
bash open_isaac.sh --camera optics_right
bash open_isaac.sh --camera optics_head
```

原生 USD 入口为 [generated/g1_o6_white_table_basket.usda](generated/g1_o6_white_table_basket.usda)。最大的机器人 USD 使用无损 gzip 保存，以缩小传输体积；启动和重建脚本会自动校验并解压。若直接在 Isaac Sim 中打开 USD，请先执行上面的 `verify_package.py --extract`。脚本启动默认暂停，并在全景和光学检查视角显示 RGB/IR1/IR2 光心与光轴。

```bash
# 场景、三路 RGB、带光学标记的相机近景
bash open_isaac.sh --headless --frames 2 --capture --capture-rgb --capture-optics
# 不带辅助线的相机外观检查
bash open_isaac.sh --headless --frames 2 --capture-optics --hide-optical-guides
# 本体正面、侧面和背面
bash open_isaac.sh --headless --frames 2 --capture-appearance
```

## 调色与重建

G1、O6 手部和 D435i 材质分别由 `g1_appearance.py`、`hand_appearance.py`、`d435_appearance.py` 管理，调色配置在 `overrides/`。仅调整材质时：

```bash
"$ISAAC_PYTHON" -m pip install -r requirements-tools.txt
bash rebuild_scene.sh
bash open_isaac.sh --camera overview
```

重建原始支架/法兰或机器人 USD 时，先阅读 [OPERATIONS.md](OPERATIONS.md) 中的几何和装配记录。该文件也保留了原工作站的命令记录；在其他机器使用上面的 `ISAAC_PYTHON` 和以下通用 USD 工具入口：

```bash
"$ISAAC_PYTHON" run_with_usd.py validate_d435_optics.py
"$ISAAC_PYTHON" run_with_usd.py validate_flange_pairing.py
"$ISAAC_PYTHON" run_with_usd.py validate_hand_seating.py --check
"$ISAAC_PYTHON" run_with_usd.py validate_head_center.py
```

## 内容与依据

- `assets/`：固定于上游 `ff084bcc5d2da7ed64936dff50a5e36f05e340c3` 的原件；`source_sha256.txt` 校验原始字节。
- `overrides/`：用户修正版 USDZ、派生 STL、装配变换、名义光学坐标和材质配置。
- `generated/`：可直接打开的 USD、渲染图、装配与光学检查记录。
- `package_manifest.json`：本目录发布文件清单与 SHA-256。
- `provenance/`、[NOTICE.md](NOTICE.md)：保留原来源和许可记录，不为第三方模型统一授予新许可证。

官方参考图片以 URL 和摘要记录，发布包只包含本场景自己的渲染预览。相机颜色依据 [D435i 官方图](https://www.realsenseai.com/wp-content/uploads/2025/07/D435i.png)，机器人外观依据 [Unitree G1](https://www.unitree.com/g1/)；PBR 参数是外观近似，不是厂家油漆色号。

[顶部相机](generated/isaac_optics_head_clean.png) · [左腕相机](generated/isaac_optics_left_clean.png) · [右腕相机](generated/isaac_optics_right_clean.png) · [本体正面](generated/isaac_appearance_front.png)
