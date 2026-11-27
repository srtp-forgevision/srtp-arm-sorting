# SRTP 机械臂双线分拣仿真

基于 MuJoCo 的 Franka Panda 工业分拣工位。机械臂位于两条反向运行的滚筒输送线之间，腕部安装 RealSense D435i 模型，通过相机画面确认橙色方块，再转身 180° 放到后方输送线上。

![双线分拣工位和腕部相机画面](docs/panda_sorting_preview.jpg)

前线每隔 18 秒仿真时间送入一个 5 cm 方块，到取件位后停靠。固定程序用相机取件区域内的橙色像素触发抓取，依次执行下降、夹紧、抬升、转身、放置与复位。后线持续反向输送。未满足颜色条件的工件沿前线直行。

## 安装和运行

已在 Windows x64、Python 3.13.15、MuJoCo 4.0.1 上核验。相机采集和三维窗口需要可用的 OpenGL 显卡驱动。

在 PowerShell 中执行以下命令。

```powershell
git clone https://github.com/srtp-forgevision/srtp-arm-sorting.git
cd srtp-arm-sorting
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\run_demo.cmd
```

关闭三维窗口即可退出。直接运行控制程序可使用 `.\.venv\Scripts\python.exe sorting_cell.py`。

## 检查连续分拣

```powershell
.\.venv\Scripts\python.exe sorting_cell.py --check 10
```

检查程序跑完指定数量的工件后退出，验证前线送件、腕部画面、双指夹持、180° 转角、搬运净空和后线反向出料。已通过连续 10 件测试。

## 腕部相机

三维窗口运行时，在同一台电脑的浏览器里打开终端打印的地址，默认是 [腕部相机预览](http://127.0.0.1:8765/)。端口被占用时会自动选择其他端口，也可以通过 `--port 8770` 指定。

| 路径 | 内容 |
| --- | --- |
| `/` | 实时 RGB 预览 |
| `/rgb.png` | 最新一帧 640 × 480 RGB |
| `/frame.npz` | RGB、米制深度、内参、光学位姿和仿真时间 |
| `/status.json` | 当前工序、相机时间戳、进料与出料数 |

采样频率为每 0.1 秒仿真时间一帧，RGB 与深度使用相同的模拟投影。可在 `sorting_cell.py` 的检查工序中替换颜色判据，接入视觉识别模型。接口格式及 Python 读取示例见[双线分拣说明](双线分拣说明.md)。

## 场景文件

| 文件 | 用途 |
| --- | --- |
| `sorting_cell.xml` | 双线工位 MJCF 入口 |
| `sorting_cell.py` | 节拍、分拣动作和结果核验 |
| `models/conveyor.xml` | 电机驱动滚筒线 |
| `models/franka_emika_panda/panda_wrist.xml` | Panda 与腕部相机装配 |
| `wrist_camera.py` | RGB-D 采集和 HTTP 接口 |
| `panda_kinematics.py` | 垂直抓取姿态的逆运动学 |

模型及其关联网格随仓库提供。直接在 MuJoCo 中加载 `sorting_cell.xml` 可检查场景结构，自动进料和抓放由 `sorting_cell.py` 驱动。

初版桌面取件场景保留在 `workcell.xml` 和 `pick_place.py`，可运行 `.\.venv\Scripts\python.exe pick_place.py` 查看。

机械臂与相机模型的来源、许可证及支架修改说明见[第三方模型来源](THIRD_PARTY.md)。
