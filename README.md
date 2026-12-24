# SRTP 机械臂双线分拣仿真

本项目为重庆大学 SRTP 课题《人机协同视觉检测与智能分拣装置设计与开发》的内部代码与模型仓库，当前默认场景为 MuJoCo 电缆防水接头分拣工位，保留原有端盖和桌面演示。

## 电缆防水接头分拣

[工位实景渲染](docs/gland/gland_overview.png) · [正上方视图](docs/gland/gland_top.png) · [流程布局图](docs/gland/layout.png) · [布局图 SVG](docs/gland/layout.svg) · [设计草图](docs/gland/concept.png)

布局图绘制于编号分流阶段，当前版本使用腕部深度图进行初检。

[腕部 RGB-D 检测与 31 张照片的试验结果](vision/README.md) · [腕部成像噪声对照实验](vision/NOISE.md)

双击 `run_noisy.cmd` 可运行中度噪声演示。`run_demo.cmd` 仍默认使用理想成像。网页显示当前模式和抓取前检测框。

- 双击 `run_demo.cmd` 自动演示，双击 `run_review.cmd` 启动人工复核。两种模式都会打开本地腕部检测网页。双击 `run_endcap.cmd` 运行原版 NEMA 17 端盖演示。
- 固定相机拍摄上料图像。机械臂根据腕部深度图计算接头长轴方向并对齐夹爪。合格件放入右侧绿箱，有偏差件放入左侧红箱。待复核件进入后方八工位独立环线，复核后再次抓取。
- 主皮带间歇进给，环线转动时主线仍可继续作业。网页显示接头原图、托盘号、零件序号和图像版本。复核前核对三项信息，提交后等机械臂空闲再执行。缓存满载时暂停进料。程序在二次抓取前核对记录及工件和托盘的实际接触，异常时停止。
- 三份 STL 来自组内提供的《三种完整零件模型》压缩包，分别保存为 `models/cable_gland/{good,defect,uncertain}.stl`。每次循环按待复核、完好、有偏差上料，水平朝向随机。抓取前使用腕部深度图测量壳体凹陷并分流。自动演示将待复核件在环线等待后隔离至红箱。人工模式按网页提交的结论分箱。待复核不是最终质量标签。
- 物理近似包括 22 g 盒形接触包络、速度驱动带面和按轨迹驱动的托盘。接头自由运动，夹爪靠摩擦搬运，落盘补偿使用仿真位姿。连续演示会回收较早入箱的模型。仿真参数尚未标定到实物。
- `gland_cell.xml` 定义场景，需通过 `gland_cell.py` 初始化驱动、托盘与接头池。网页地址见终端，默认 http://127.0.0.1:8765/ 。`/inspection.png` 为最近的上料图，`/rgb.png` 和 `/frame.npz` 为腕部图像及深度数据。事件记录写入 `outputs/logs`，格位 0 表示未入缓存。关闭窗口结束运行。

## 当前进度

- [x] 初版桌面取放仿真（`workcell.xml`、`pick_place.py`）
- [x] Panda 双滚筒线工位与 RealSense D435i 腕部相机 RGB-D HTTP 接口（`sorting_cell.xml`、`wrist_camera.py`）
- [x] NEMA 17 电机前端盖模型接入双线分拣与 RGB-D 位姿对正抓放（已通过 10 件连续校验，标签 `checkpoint/nema17-sorting`；原橙色方块基线见 `baseline/orange-cube`）
- [x] 接头腕部深度图凹陷检测与三路分流（仿真规则版）
- [ ] 基于实物公差和独立样本校准判定阈值
- [x] 防水接头八格缓存、网页复核、仿真身份核验与事件记录
- [ ] 真实身份识别与守恒残差分析

## 快速运行

已在 Windows x64、Python 3.13.15、MuJoCo 4.0.1 验证通过（三维窗口与离屏渲染需可用 OpenGL 驱动）：

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\run_demo.cmd
.\run_demo.cmd --check 4 --seed 77 --preview  # 输出两张场景图到 outputs/images
.\run_endcap.cmd --check 10
```

## 目录与协作约定

- 核心脚本与场景：`gland_cell.py`、`gland_cell.xml`、`wrist_inspection.py`、`review.html`、`sorting_cell.xml`、`sorting_cell.py`、`wrist_camera.py`、`panda_kinematics.py`、`workcell.xml`、`pick_place.py`、`run_demo.cmd`
- 三维模型资产：`models/`（Panda 机械臂、D435i 相机、腕部支架、滚筒线、NEMA 17 前端盖）
- 技术与来源说明：[双线分拣说明](docs/双线分拣说明.md) · [第三方模型来源](docs/THIRD_PARTY.md) · 计划目录 `docs/plans/`
- 仓库规范：`.gitattributes` 统一文本为 LF（`.cmd` 为 CRLF），`.venv/`、`.tools/`、`outputs/` 等本地目录已由 `.gitignore` 排除
- 提交信息约定：采用 Conventional Commits 格式 `<type>(<scope>): <subject>`（常用类型：`feat` / `fix` / `docs` / `style` / `refactor` / `chore`）
