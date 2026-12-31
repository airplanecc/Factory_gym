# 南化罐区巡检场景与四轮机器人

本项目在 NVIDIA Isaac Gym 中加载罐区、厂棚、仪表房、坡道和南化四轮巡检机器人。17 个巡检点对应 22 项设备任务、22 根可独立控制的表针。解压后直接使用 `generated/` 内的场景和路径即可。所有命令都在包含本文件的目录执行。

![机器人与换热器](examples/robot.png)

[厂区全景](examples/factory_3d.png) · [设备与建筑](examples/field_views.png) · [巡检轨迹](examples/patrol.png) · [漏液对照](examples/inlet_states.png)

## 首次运行

使用 Linux x86-64、Isaac Gym Preview 4 和兼容的 Python 3.8 环境。SDK、显卡驱动和 Python 环境由使用方提供。已配置 Isaac Gym 的同事可以直接导出下面两个变量并验证。将示例路径替换为本机路径。SDK 根目录下应能找到 `python/isaacgym`。

```bash
export ISAAC_GYM_ROOT=/opt/isaacgym
export ISAAC_GYM_PYTHON=/path/to/conda/envs/isaacgym/bin/python
bash launch.sh validate
```

初次配置时，在兼容环境中安装 SDK 的 Python 包及 NumPy、Pillow。优先使用 SDK 自带的环境说明。

```bash
"$ISAAC_GYM_PYTHON" -m pip install -e "$ISAAC_GYM_ROOT/python"
"$ISAAC_GYM_PYTHON" -m pip install "numpy<1.24" Pillow
```

验证成功会显示 `PhysX step OK`、17 个点位、22 台设备和 22 个仪表关节。验证和行驶使用 CPU PhysX。截图需要可用的图形设备，交互窗口还需要桌面显示。多卡环境可在截图命令后加 `--graphics-device 1` 选择设备。

## 查看、行驶和拍照

```bash
bash launch.sh viewer
bash launch.sh overview --detail robot --width 1600 --height 1200
bash launch.sh patrol
bash launch.sh capture --width 1600 --height 1200 --output captures/all
```

- `viewer` 打开场景。机器人初始位置在 3 号点西南约 1.56 m，朝向换热器。执行 `overview` 可生成俯瞰图，局部选项有 `robot`、`shed`、`building`、`room_exterior`、`ramp`。
- `patrol` 无窗口运行，通过轮速控制机器人到达 2 号点，随后按任务顺序行驶到 20 号点。校验半径 0.35 m，输出 `captures/patrol.json` 中的停车位置、误差、轨迹和 2 号点状态。10 号点经南侧坡道进出，18 号点规划位置向西偏移 0.32 m。
- `capture` 在预设机位分别拍照，输出 PNG 和 `report.json`。命令行的 `--device` 使用设备编号，点位和设备对应关系见 [点位表](generated/station_assets.csv)。拍照和行驶独立运行，车载相机与自主识别需另行接入。
- 每次创建场景独立抽取 2 号点状态，正常与漏液各占 50%。同一场景内状态固定，报告中的 `inlet_state` 为实际值。积水采用静态视觉几何，分割编号 3003。

```bash
bash launch.sh capture --device 3 --inlet-state normal --output captures/normal
bash launch.sh capture --device 3 --inlet-state leak --output captures/leak
bash launch.sh capture --device 6 --readings 6=10,35,65,90 --output captures/gauges
```

## 代码接入

`run.py` 演示创建仿真、渲染与释放资源，`patrol.py` 演示底盘控制。先导入 Isaac Gym，再导入 PyTorch。创建 Z 向上的 sim 之后，在 `gym.prepare_sim(sim)` 前调用以下代码。

```python
from isaac_scene import FactoryScene

scene = FactoryScene(gym, sim, graphics=False, inlet_state="normal")
robot = scene.actors["nanhua"]
joints = gym.get_actor_dof_dict(scene.env, robot)
stop = scene.stations[10]["base_world"]
target = scene.tasks[14]["look_at_world"]
```

需要渲染时用 `graphics=True` 并提供图形设备。机器人已随场景自动创建。车头为 +X，左为 +Y。四个车轮使用速度控制，`pan_joint` 和 `tilt_joint` 使用位置控制。云台挂点为 `sensor_link`。独立模型和使用说明见 [机器人目录](南化机器人urdf/nanhua_v2/README.md)。运行场景实际读取 [机器人 URDF](generated/assets/nanhua/nanhua.urdf)，请与同级 meshes 目录一起移动。

## 数据与重建

- `generated/scene.json` 为场景清单，`generated/assets/` 包含 URDF、OBJ 和贴图，`generated/route.json` 保存行驶路径。扫描残片已从默认渲染和碰撞中移除，`scan_mesh.npz` 仅供离线复核。
- 原始现场资料单独保管。运行预生成场景无需原始数据。若要从头重建，请在项目上一级放置 `罐区地图/scans.pcd`、`巡检点位说明/巡检点位说明.docx` 及 `巡检点位说明/点位图片/`。项目内 `南化实景细节/` 需要 4号巡检点仪表细节2.jpg、4号巡检点仪表细节3.jpg、10号巡检点仪表细节.jpg。
- 重建单独使用 Python 3.10+、NumPy、SciPy、Pillow 9.1+、Shapely 2 和 DejaVu 字体。修改 `site.json` 后依次运行 `python reconstruct.py` 和 `python route_check.py`，再用启动脚本验证。路径检查采用当前布局的中间点和机器人外接圆，调整障碍后需重新核对。
- 实拍参考通过视频中的管组、换热器、控制柜、仪表房和坡道顺序匹配。建筑、管线和设备位姿为估计。现场画面仅用于部分静态表面，指针由关节驱动。10 号点室内地坪比室外高 0.28 m。

## 坐标与现场校准

- 按约定采用单位变换，将 Word XY 直接映射到 PCD XY，单位为米，Z 轴朝上。室外地坪取 Z = −0.62 m，相机默认高出地坪 1.25 m。17 点中有 10 点在 3 m 内有地面候选点，这些点的局部 Z 中位数介于 −0.69 m 和 −0.54 m。保留统一地坪供仿真，局部地坪高程仍需实测。
- 19 号点原文的 X 为 `--50.16`，按 `-50.16` 解释，并在清单中保留原文。
- 8 号点原坐标 `(-48.12, 8.77)` 落在低位扫描网格中。保留原坐标，仿真停靠位置用 `(-48.12, 8.02)`。其到最近低位扫描体素的平面距离以 survey_review.json 为准。这一距离仅用于检查扫描障碍，实际通行空间取决于机器人尺寸与路径。
- 球罐以点云候选面进行稳健球面拟合。三座罐候选点的绝对径向残差中位数分别由 0.555、0.627、0.152 m 降至 0.463、0.145、0.072 m。第一座的候选区包含较多支架等非球面点，拟合参数仍属估计。
- 逐台对照现场照片核查设备类别与仪表数量。12 号改为有软管盘的设备墙，23、26 号改为带钢架及管路的球罐局部。设备 URDF 是根据照片和点云制作的简化模型。
- 复核文件记录了每个目标的近邻点距离。近邻点只是覆盖证据。现有平面图编号与巡检表之间缺少可配准的同名控制点，照片也没有相机位姿。每个点位记录最近扫描点及平面距离，停靠坐标使用上面的映射。22 台设备的位置与朝向保留为照片估计。

扫描网格在原三角拓扑上平滑，顶点移动不超过约 0.108 m。球罐增补了示意检修平台、护栏和爬梯，设备增加了箱门五金、软管盘、法兰等细节。

## 可控表盘

各仪表由固定外壳、带独立 UV 的固定盘面以及绕局部 X 轴旋转的指针组成。表盘的 PNG 重新绘制，包含刻度、数字和部分仪表的单位与色带。本地执行重建时，现场照片提取到 `generated/references/` 供比对。0–100 是无量纲模拟量程，现场量程和单位需根据表型号或清晰的正面资料校准。

在 `gym.prepare_sim(sim)` 后或两次仿真步之间调用 `scene.set_gauge_readings(6, [0, 25, 75, 100])`，6 号设备依次为柜上从左至右三表及旁侧管线表，14 号设备依次为左上、右上、中、下。两表按从左到右排列。用 `scene.gauge_readings(6)` 从当前关节位置读取数值，可与照片一同用于合成数据标注。
