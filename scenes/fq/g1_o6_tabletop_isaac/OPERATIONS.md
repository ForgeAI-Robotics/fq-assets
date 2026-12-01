# G1/O6 可乐入篮场景操作手册

场景由 G1/O6、白色圆桌、可乐罐和篮子组成，使用本机 `agile_env` 中的 Isaac Sim 5.1。启动后场景暂停，可从全景或三路 RGB 相机检查摆位。当前场景的验收范围是资产加载、视角和渲染。

| 文件 | 用途 |
| --- | --- |
| [open_isaac.sh](open_isaac.sh) | 本机启动入口 |
| [g1_o6_white_table_basket.usda](generated/g1_o6_white_table_basket.usda) | 完整场景 |
| [g1_o6_v018.usd](generated/g1_o6_v018.usd) | 导入后的 G1/O6 机器人 |
| [latest_asset_selection.json](latest_asset_selection.json) | 上游版本与源文件索引 |

源资产固定在 `fq-assets` 提交 `ff084bcc5d2da7ed64936dff50a5e36f05e340c3`。机器人为 0.1.8，圆桌为 0.1.3，可乐为 0.1.1，篮子为 0.1.2。导入时移除了 `o6_left_camera_adapter` 和 `o6_right_camera_adapter` 两块旧转接件网格，D435i 外壳和腕部相机坐标系仍用于视角定位。 [资产来源](START_HERE.txt)

腕部装配已改为以支架与转接法兰的两条 Ø3 mm 孔轴配准（孔距 22 mm），修正支架沿腕部 Y 轴的 180° 装反。相机安装在修正后支架的朝手掌侧板面，镜头沿腕部 +X 朝向作业区，壳体后平面与板面预留 0.02 mm；RGB/depth 相机与光轴通过同一相机外壳变换保持一致。右相机先前的视觉估计倾角改为与安装面平行的名义姿态，尚未进行真机手眼标定。支架与法兰的配合位姿保留；手部底座按四个凸台的插入深度单独调整，见下文。先前累计内移 4.6998 mm 的组件参考框架保留；旧版本的 −4.2 mm 腕端肩面距离不再适用于翻转后的面方向，跟踪同一网格肩面现在得到有向差约 +3.3 mm，此值仅作追踪，不能解释为原来的安装净间隙。

旧转接法兰的插舌外缘圆角存在约 0.08 mm 采样穿插，派生仿真网格作最大 0.15 mm 局部让位，向 X=59 mm 的原法兰板平滑过渡。孔周几何（|Z|<20 mm）及手部端面不变，原始 STL 和用户 USDZ 均保留。让位生成脚本：`prepare_flange_fit.py`；实际 USD 检查：`validate_flange_pairing.py`；[孔位与穿插采样报告](generated/flange_pairing_validation.json)。右支架源网格非闭合，因此采样结果不等同于实体布尔零交集或加工装配验收。

左右 `o6_left_hand_base_link` / `o6_right_hand_base_link` 外壳参考真机照片设为浅银灰、略带灰绿色：sRGB `#C4CCC7`，金属度 0.35、粗糙度 0.38。材质在 `assemble_scene.py` 中覆盖，仅作用于这两个可视网格；为照片外观近似配色。

双手其余 22 个手指可视网格由 `hand_appearance.py` 配色：指节外壳为银灰色，指根、拇指根连接件和独立指腹垫为深石墨灰。使用 USD 面材质分区，指根边界按照片近似，保持几何与关节参数。

左右 `o6_*_camera_bracket_two_piece` 已改用用户提供的修正版 USDZ：右侧 `unitree-g1-docking-cameras-1-right-fix.usdz`，左侧 `unitree-g1-docking-cameras-1-left-fix_mirrored_closed.usdz`。原件及归一化 STL 存于 `overrides/wrist_brackets/`，`manifest.json` 记录校验和、单位及刚体坐标变换。导入器使用这些替换网格，当前方向由配合孔轴决定，不再采用旧包围盒配准。

手部与转接法兰按四凸台插接装配：孔中心为 `(Y,Z)=(±10,±10) mm`，凸台高 2 mm，法兰沉孔深 2.2 mm。此前凸台尖端抵在法兰面上，手部肩面悬空约 2 mm；现在左右 `*_o6_hand_base_link` 相对法兰沿局部 X 内移 2 mm（手根位置 65→63 mm），肩面与法兰面贴合，底部余量约 0.2 mm。整只手及手指关节随根节点移动，支架、法兰、相机不随之移动。检查脚本 `validate_hand_seating.py --check` 直接读取组装 USD，报告见 [四凸台装配测量](generated/hand_seating_validation.json)。

### G1 本体配色（2026-12-01）

G1 本体按[宇树官方 G1 产品图](https://www.unitree.com/g1/)和[官方商店](https://shop.unitree.com/collections/humanoid-robot/products/unitree-g1)调整为银灰金属外壳、深石墨色头颈与腰髋、黑色脚部。官方 [G1 URDF](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/g1_29dof.urdf)用于核对部件名称；下面数值是官方图片的外观近似，**不是厂家公布的油漆色号或实测反射率**。

| 材质区域 | sRGB 基色 | 金属度 | 粗糙度 |
| --- | --- | --- | --- |
| 躯干、肩臂、腿部银灰外壳 | `#B8BDC2` | 0.55 | 0.44 |
| 头颈深石墨外壳 | `#24282D` | 0.15 | 0.32 |
| 腰部、骨盆、髋部机构 | `#25282C` | 0.45 | 0.34 |
| 肘/膝内侧电机端盖、前臂电机套环 | `#25282C` | 0.50 | 0.28 |
| 脚部橡胶外观 | `#191C20` | 0.00 | 0.65 |
| 胸前文字 | `#292C30` | 0.10 | 0.40 |

配置：[palette.json](overrides/g1_appearance/palette.json)；实现：[g1_appearance.py](g1_appearance.py)。配置中的 sRGB 颜色转换到线性空间后写入 `UsdPreviewSurface`。肘、膝内侧端盖按源 STL 中的独立连通部件分色，外侧银色端盖保留；前臂套环以局部 X=71 mm 的现有台阶为分界。原始网格、装配位置、关节、碰撞、D435 光学参数和 O6 手部材质保持不变。

在 `fq_assets_latest` 目录内运行：

```bash
# 打开本体配色检查视角；仅当前会话隐藏桌子、可乐和篮子
bash open_isaac.sh --camera appearance_front
bash open_isaac.sh --camera appearance_side
bash open_isaac.sh --camera appearance_back

# 导出正常场景全景及三张本体配色检查图
bash open_isaac.sh --headless --frames 2 --capture --capture-appearance
```

配色检查视角隐藏光学辅助线，正常全景仍显示光心与光轴。使用 `bash open_isaac.sh --camera overview` 重开完整场景。修改调色配置后，执行下面命令重新组装场景，无需重新导入机器人：

```bash
usd_lib_dir=(/home/lgj_4090/miniforge3/envs/agile_env/lib/python3.11/site-packages/isaacsim/extscache/omni.usd.libs-*)
env PYTHONPATH="${usd_lib_dir[0]}" \
  LD_LIBRARY_PATH="${usd_lib_dir[0]}/bin:/home/lgj_4090/miniforge3/envs/agile_env/lib" \
  /home/lgj_4090/miniforge3/envs/agile_env/bin/python assemble_scene.py
```

[修改前全景](overrides/g1_appearance/before_isaac_overview.png) · [当前全景](generated/isaac_overview.png) · [正面](generated/isaac_appearance_front.png) · [侧面](generated/isaac_appearance_side.png) · [背面](generated/isaac_appearance_back.png)

发布包仅记录官方参考图片的 URL，URDF 保存在 `overrides/g1_appearance/references/`，来源 URL 保存在调色配置中。材质绑定明细写入 `generated/scene_report.json` 的 `g1_appearance` 字段。

验证结果：34 个本体网格已绑定新材质，6 个面材质分区通过 USD 完整性检查；原场景已有的 11,144 个属性值与修改前相同，源资产 SHA-256 校验和 D435 光学帧检查通过。见[本次配色验证记录](generated/g1_appearance_validation.json)。

### 三台 D435i 外观配色（2026-12-01）

顶部、左腕、右腕相机统一参考 [RealSense 官方 D435i 产品图](https://www.realsenseai.com/wp-content/uploads/2025/07/D435i.png)，将原来全银灰色的 CAD 材质改为：

| 部位 | sRGB 基色 | 外观 |
| --- | --- | --- |
| 金属外壳、前盖银色边框 | `#BBC0C4` | 银灰金属，金属度 0.65、粗糙度 0.38 |
| 前面板 | `#12161B` | 黑色亮面，带清漆反射 |
| RGB、红外镜头表面 | `#10171A` | 深色低粗糙度镜片 |
| 红外投射器窗口 | `#1B3026` | 轻微偏绿的深色镀膜外观，不发光 |
| 光学金属环 | `#777C80` | 深银灰金属 |
| 内部塑料与接口内衬 | `#171A1E` | 深色哑光 |

这些颜色是官方图片的外观近似，不是官方公布的材料色号。镜片材质仅表达外观，没有模拟透镜折射。沿用源 CAD 的独立面片分区，没有新增遮挡相机的盖板；三台外壳位姿、安装孔、RGB/IR 光学帧、内参以及头部已有的通光处理均保留。

实现：[d435_appearance.py](d435_appearance.py)；配置与来源：[palette.json](overrides/d435i_appearance/palette.json)。调色后执行上面的 `assemble_scene.py` 命令重建，再打开场景。

```bash
# 近看相机新配色，保留光心与光轴显示
bash open_isaac.sh --camera optics_left
bash open_isaac.sh --camera optics_right
bash open_isaac.sh --camera optics_head

# 无辅助线的三台相机材质检查图，文件名带 _clean，不覆盖光轴检查图
bash open_isaac.sh --headless --frames 2 --capture-optics --hide-optical-guides

# 同时刷新全景、三路传感器画面及带光学标记的近景
bash open_isaac.sh --headless --frames 2 --capture --capture-rgb --capture-optics
```

[顶部外观](generated/isaac_optics_head_clean.png) · [左腕外观](generated/isaac_optics_left_clean.png) · [右腕外观](generated/isaac_optics_right_clean.png) · [配色验证记录](generated/d435_appearance_validation.json)

本次覆盖 58 个可视网格，6 个面材质分区通过 USD 完整性检查。与配色前比较，已有的 11,294 个属性值相同；源资产 SHA-256 校验、三台相机光学帧检查及三路 RGB 渲染通过。

## 打开场景和切换相机

```bash
cd "<checkout>/scenes/fq/g1_o6_tabletop_isaac"
bash open_isaac.sh
```

视窗打开后，在视窗顶部的相机下拉菜单选择对应节点。也可以在启动时指定视角。场景文件更新后，用启动命令重开窗口以加载当前 USD。

| 视角 | 启动命令 | Isaac 相机节点 |
| --- | --- | --- |
| 全景 | `bash open_isaac.sh --camera overview` | `Overview` |
| 头部 RGB | `bash open_isaac.sh --camera head` | `d435i_head_rgb` |
| 左腕 RGB | `bash open_isaac.sh --camera left` | `d435i_left_rgb` |
| 右腕 RGB | `bash open_isaac.sh --camera right` | `d435i_right_rgb` |

腕部画面沿资产定义的安装方向显示，桌面在画面里可能是侧向的。检查摆位时先用全景找物体，再切到对应相机确认物体是否入画。

### 在场景中查看光心和光轴

全景及装配近景默认开启辅助标记，每台 D435i 分开显示三个光学中心：绿色 RGB、青色左红外/原生深度、紫色右红外。半径 1 mm 的球心才是光学原点；80 mm 箭头沿成像前向，前盖上的细圆环仅标示轴线穿过前玻璃的位置。IR 投射器不是成像相机，不设光心标记。

相机正面按下方检查图的朝向，从左向右的窗口为 **IR2（右红外）→ IR TX（红外投射器）→ IR1（左红外/原生深度）→ RGB**。窗口旁已有相应文字标签；黄色 `IR TX` 只有身份说明，没有成像光心或光轴。第二个较大的圆窗属于投射器，第四个较小的窗口属于 RGB；不能按窗口大小判断功能。这里的左右红外名称采用设备自身坐标，面对相机时左右相反。相机倒置时画面中的顺序也会反转。

依据：[RealSense 官方投射器位置图（图 1）](https://dev.realsenseai.com/docs/projectors/)及[官方 D435 名义光学坐标](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d435.urdf.xacro)。D435i 官方模型复用 D435 外壳和光学布局。相机材质现已按官方外观分区；窗口功能仍以官方布局和文字标记为准。

在视窗的显示菜单中切换 **Show by Purpose → Guide**，可以显示或隐藏这些标记。用 `--camera head`、`--camera left` 或 `--camera right` 启动时默认隐藏 Guide。全景截图包含光心和光轴，三路 RGB 导出保留原始画面。

## 批量截图与命令行验证

```bash
# 导出头部、左腕、右腕三张 640×480 RGB 截图
bash open_isaac.sh --headless --frames 2 --capture-rgb

# 单独导出右腕视角
bash open_isaac.sh --headless --frames 2 --camera right --capture

# 导出全景，供核对整体布局
bash open_isaac.sh --headless --frames 2 --camera overview --capture
```

输出固定写入 `generated/`，同名 PNG 会被覆盖。终端出现 `OPEN_VALIDATED` 表示这一次打开和所选截图操作结束。每次运行会更新 [open_validation.json](generated/open_validation.json)，其中 `camera` 是视窗所选相机，`captured_views` 是该次导出的视角。启动或渲染失败时先看终端回溯，再检查 `logs/open_error.txt`。

[全景图](generated/isaac_overview.png) · [头部 RGB](generated/isaac_rgb_head.png) · [左腕 RGB](generated/isaac_rgb_left.png) · [右腕 RGB](generated/isaac_rgb_right.png)

## 光心与标定核对

- **三维光心**与资产中的 RGB optical site 同点，光轴方向按相机坐标约定一致。三路光心均位于各自 D435i 外壳坐标系约 `(+32.5, 0, −4.3) mm` 处，距外壳坐标原点约 32.8 mm。 [场景相机报告](generated/scene_report.json)
- **二维图像主点**在 640×480 下约为 `(324.63, 253.83) px`，对应 `fx = 604.74 px`、`fy = 604.22 px`。该组数值已用生成 USD 的投影矩阵复核。 [场景相机报告](generated/scene_report.json)
- **真机对齐**仍待独立标定验证。三台外壳内部光学坐标采用统一官方名义模型，保留参考内参；历史头部设备外参没有套用到三台设备，缺少逐台相机的实测标定。现有记录无法确认真仿光心、光轴或像素投影达到 100% 对齐。 [头部标定记录](assets/fq/robots/g1_o6/head_camera.json) · [双腕资产说明](assets/fq/robots/g1_o6/asset.json#L95)

从 `generated/scene_report.json` 查看三路光心、内参和依赖检查结果。

```bash
python3 - <<'PY'
import json
from pathlib import Path

report = json.loads(Path("generated/scene_report.json").read_text())
print(json.dumps(report["rgb_cameras"], indent=2, ensure_ascii=False))
print("未解析的 USD 依赖", report["unresolved"])
PY

# 校验固定版本的源资产
sha256sum --quiet --check source_sha256.txt
```

### 重新转换修正版支架 USDZ

在 `sim2real/fq_assets_latest` 下运行（输入文件及旋转、平移参数在 `overrides/wrist_brackets/manifest.json`）：

```bash
usd_lib_dir=(/home/lgj_4090/miniforge3/envs/agile_env/lib/python3.11/site-packages/isaacsim/extscache/omni.usd.libs-*)
env PYTHONPATH="${usd_lib_dir[0]}" LD_LIBRARY_PATH="${usd_lib_dir[0]}/bin:/home/lgj_4090/miniforge3/envs/agile_env/lib" /home/lgj_4090/miniforge3/envs/agile_env/bin/python prepare_bracket_overrides.py
```

接着运行 `/home/lgj_4090/miniforge3/envs/agile_env/bin/python prepare_flange_fit.py` 生成局部让位法兰。随后按本文原有导入和场景组装流程运行 `import_robot.py`、`assemble_scene.py`，再用相同 USD Python 环境运行 `validate_flange_pairing.py` 验证孔轴与穿插采样，运行 `measure_wrist_mount.py --check` 记录肩面坐标。转换保留源几何，烘焙 USD 层级变换及毫米单位，仅作刚体配准；左右件分别使用所提供的文件，不再次镜像。

### 查看支架与法兰配合近景

```bash
cd <checkout>/scenes/fq/g1_o6_tabletop_isaac
bash open_isaac.sh --camera mount_left
bash open_isaac.sh --camera mount_right
# 无窗口保存近景：
bash open_isaac.sh --headless --frames 2 --camera mount_left --capture
```

近景截图写入 `generated/isaac_rgb_mount_left.png` 或 `generated/isaac_rgb_mount_right.png`。

一次更新全景、三路传感器和三个装配近景：

```bash
bash open_isaac.sh --headless --frames 2 --capture --capture-rgb --capture-mounts
```

### 相机与支架安装孔检查

当前 USD 两侧相机与支架孔距均约 45 mm。通过沿孔深多截面测量，左侧最大横向中心偏差约 0.0171 mm，右侧约 0.0131 mm，说明孔位近似同轴，非零误差。相机孔截面约 Ø2.50 mm；支架具有螺纹形状，采样径向直径约 2.974–3.541 mm，不能把孔位对齐解释为孔径相等。检查过程中没有移动相机或改动孔径。详见 [相机安装孔测量报告](generated/camera_mount_hole_validation.json)。

顶部相机装配近景（用于核对外壳与头部开槽，不等同于 RGB 视角）：

```bash
bash open_isaac.sh --camera mount_head
```

顶部相机已按外壳可见网格的横向包围盒中心居中：相对原始姿态沿 torso +Y 移动约 37.0947 mm，高度、前后位置和旋转不变。RGB/native-depth/aligned-depth 相机和光学坐标同步移动；RGB 光心因镜头在外壳内偏置，现在 Y≈32.982 mm，并不是光心居中。用原始完整头壳重建居中槽口，同时重建 5 个凸碰撞代理，恢复原偏置槽口区域，约留 2 mm 余量。源文件不改动，派生文件在 `overrides/head_center/`。[居中与槽口检查报告](generated/head_center_validation.json)。

重新生成居中头部派生资产（在 `sim2real/fq_assets_latest` 下）：

```bash
# 若本地工具目录缺少布尔运算依赖，先安装：
/home/lgj_4090/miniforge3/envs/agile_env/bin/python -m pip install --no-deps --target runtime/python_tools manifold3d==3.5.5
/home/lgj_4090/miniforge3/envs/agile_env/bin/python prepare_head_center.py
```

再运行 `import_robot.py` 和 `assemble_scene.py`；使用上述 USD Python 环境运行 `validate_head_center.py`，检查实际 USD 中外壳居中及槽口无交叠。头部调整不代表新增真机手眼标定。

## D435i 光学坐标与透视显示

三台型号均由用户确认为 D435i。依据 [官方 D435 URDF](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d435.urdf.xacro)（[D435i 模型复用它](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d435i.urdf.xacro)）与 [D400 数据手册](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf)定义。以外壳网格坐标为基准：

| 光学帧 | 中心 X/Y/Z（mm） | 显示颜色 |
|---|---|---|
| RGB | +32.5 / 0 / −4.3 | 绿 |
| 左红外 / 原生深度 | +17.5 / 0 / −4.3 | 青 |
| 右红外 | −32.5 / 0 / −4.3 | 紫 |

外壳 +Z 朝前；光学坐标 X 右、Y 下、Z 前，USD 相机沿局部 −Z 看。玻璃相对金属前面板后退 0.1 mm，原生深度起点在玻璃后 4.2 mm；RGB 使用官方 URDF 的名义共面近似，不冒充逐台真实 RGB 入瞳或标定外参。对齐到彩色的深度使用 RGB 帧，原生深度使用左 IR 帧。当前 RGB 原名义坐标本来就与官方一致，修正重点是深度坐标来源统一、补齐 IR2/IR1 帧、缩小原先过大的光心球、增加透视显示。

```bash
cd <checkout>/scenes/fq/g1_o6_tabletop_isaac
# 保留外壳，看镜头与箭头关系
bash open_isaac.sh --camera optics_head
bash open_isaac.sh --camera optics_left
bash open_isaac.sh --camera optics_right
# 透视：仅在检查视图隐藏相机外壳，显示内部光心
bash open_isaac.sh --camera optics_head --optics-xray
# 保存全景、三路纯 RGB、三套普通光轴近景与透视近景
bash open_isaac.sh --headless --frames 2 --capture --capture-rgb --capture-optics --optics-xray
```

截图为 `generated/isaac_optics_{head,left,right}.png` 和对应 `_xray.png`。透视显示仅作用于会话层，不保存到资产；三路 RGB 截图先恢复外壳并隐藏辅助几何。可复查 `validate_d435_optics.py`、[实际 USD 光学验证报告](generated/d435_optics_validation.json)及 `overrides/d435i_optics/profile.json`。

[顶部光轴近景](generated/isaac_optics_head.png) · [左腕光轴近景](generated/isaac_optics_left.png) · [右腕光轴近景](generated/isaac_optics_right.png)

### 本机实物遮挡实验记录（2026-12-01）

用户在本机 RGB 实时预览中进行遮挡实验后，确认按官方窗口对应关系处理三台仿真相机。本次接入的 USB 设备报告为 `Intel(R) RealSense(TM) Depth Camera 435`（`8086:0b07`），彩色流在 `/dev/video4`；这一台本机设备的名称不代表机器人上三台相机的逐台型号或标定结果。

本次实际使用的预览命令如下。重新插拔后先运行 `v4l2-ctl --list-devices`，再用 `v4l2-ctl -d /dev/video4 --list-formats-ext` 核对彩色节点；节点编号可能改变。

```bash
ffplay -hide_banner -f video4linux2 -input_format yuyv422 \
  -framerate 30 -video_size 640x480 -i /dev/video4 \
  -window_title 'RealSense RGB LIVE - cover one window at a time - Q to close' \
  -x 960 -y 720 -fflags nobuffer -flags low_delay
```

逐个遮挡正面窗口，观察哪个窗口被遮挡时彩色画面同时遮黑；按 `Q` 退出。此实验确认成像通道身份，不用于测量光心的毫米位置或手眼外参。
