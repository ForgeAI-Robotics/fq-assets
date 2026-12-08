# G1/O6 + Astra 可乐：三视角静态场景

包含当前机器人姿态、调整后的顶部 D435i 与左右腕相机、圆桌、篮子、Astra 可乐、灯光和材质。所有场景依赖已打包为相对路径，无需原工作目录或机器人连接。继承上级资产来源说明 `../../NOTICE.md`；Astra 可乐来自用户提供的 `coke_test_Astra_330ml.zip`，随场景保留其网格和六张贴图，未修改商标。

## 打开

先在仓库根目录运行 `git lfs pull`，然后：

```bash
cd scenes/fq/g1_o6_tabletop_isaac/variants/astra_coke_multiview_20261208
python prepare.py
# 使用已安装 Isaac Sim 5.1 的 Python 环境
python open_isaac.py
```

默认主窗口是可自由操作的第三视角，右上顶部 RGB，右下左腕 RGB。传感器视口分辨率 640×480。当前手臂下垂，因此左腕主要看到手指和地面。

```bash
python open_isaac.py --render      # 离屏生成四张预览
python open_isaac.py --single-view # 只显示第三视角
python open_isaac.py --sensor --single-view # 只显示顶部视角
```

也可在 Isaac Sim 的 File → Open 中打开解压后的 `scene.usdc`，多窗口布局需通过脚本启动。缓存与日志在本目录的 `runtime/`。

## 参数与验证

- `scene.usdc.gz`：完整展平场景；解压后所有机器人/物体变换、相机内参与外参、材质和光照均在 USD 内。
- `camera_parameters.json`：各相机原生 USD 光学参数和世界变换矩阵（USD 行向量约定）。
- `manifest.json`：场景与资源 SHA-256 校验。
- `scene_overview.png`、`head_rgb.png`、`left_wrist_rgb.png`、`coke_closeup.png`：渲染预览。
- 可乐网格尺寸约直径 58.16 mm、高 150 mm；保留原资产尺寸。
- 身体与头部沿用 `../head_pitch_20261207` 的姿态与俯仰修正。

这是已渲染验证的静态展示版本，启动程序不运行物理时间线。机器人驱动、碰撞与控制器尚未作为完整动力学任务验收；不包含操作轨迹、VLA 或 SONIC 权重。
