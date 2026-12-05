# SRTP 机械臂双线分拣仿真

本项目为重庆大学 SRTP 课题《人机协同视觉检测与智能分拣装置设计与开发》的内部代码与模型仓库，当前基于 MuJoCo 维护 Franka Panda 双滚筒线分拣工位仿真及腕部 RGB-D 相机接口。

## 当前进度

- [x] 初版桌面取放仿真（`workcell.xml`、`pick_place.py`）
- [x] Panda 双滚筒线工位与 RealSense D435i 腕部相机 RGB-D HTTP 接口（`sorting_cell.xml`、`wrist_camera.py`）
- [x] NEMA 17 电机前端盖模型接入双线分拣与 RGB-D 位姿对正抓放（已通过 10 件连续校验，标签 `checkpoint/nema17-sorting`；原橙色方块基线见 `baseline/orange-cube`）
- [ ] 零件外形几何检测与双阈值三路判定（合格 / 待检 / 不合格）
- [ ] 待检缓存格位、本地网页人工复核、三重身份核验与守恒日志

## 快速运行

已在 Windows x64、Python 3.13.15、MuJoCo 4.0.1 验证通过（三维窗口与离屏渲染需可用 OpenGL 驱动）：

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\run_demo.cmd
.\.venv\Scripts\python.exe sorting_cell.py --check 10
```

## 目录与协作约定

- 核心脚本与场景：`sorting_cell.xml`、`sorting_cell.py`、`wrist_camera.py`、`panda_kinematics.py`、`workcell.xml`、`pick_place.py`、`run_demo.cmd`
- 三维模型资产：`models/`（Panda 机械臂、D435i 相机、腕部支架、滚筒线、NEMA 17 前端盖）
- 技术与来源说明：[双线分拣说明](docs/双线分拣说明.md) · [第三方模型来源](docs/THIRD_PARTY.md) · 计划目录 `docs/plans/`
- 仓库规范：`.gitattributes` 统一文本为 LF（`.cmd` 为 CRLF），`.venv/`、`.tools/`、`outputs/` 等本地目录已由 `.gitignore` 排除
- 提交信息约定：采用 Conventional Commits 格式 `<type>(<scope>): <subject>`（常用类型：`feat` / `fix` / `docs` / `style` / `refactor` / `chore`）
