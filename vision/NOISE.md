# 腕部 RGB-D 成像扰动实验

双击 `run_noisy.cmd` 启动中度噪声演示。网页左侧显示受扰动的腕部画面，右侧显示本次抓取前的局部放大图和深度异常框。固定相机不加噪。检测用深度数据，RGB 供观察和复核。

## 运行

在仓库根目录执行下列命令。沿用主项目依赖，不需要训练模型。

```powershell
.\run_demo.cmd --imaging ideal --seed 77
.\run_demo.cmd --imaging mild --seed 77
.\run_demo.cmd --imaging moderate --seed 77 --noise-seed 2026
.\run_demo.cmd --imaging moderate --seed 77 --noise-seed 2026 --raw-noise
.\run_review.cmd --imaging strong --seed 77
.\run_noisy.cmd --check 3 --seed 77
```

`--seed` 控制上料初始朝向，`--noise-seed` 加上仿真步数控制每帧扰动，预览刷新不改变检测帧。带噪模式默认对壳体表面残差减去中位数偏移，在 3×3 邻域内保留有支持的异常点。加 `--raw-noise` 可恢复原判定规则，比较同一批噪声。自动演示的待复核件最终进入红箱隔离，没有人工标签。

## 仿真假设

| 档位 | 深度随机误差 σ | 帧偏移 σ | 深度量化步长 | 基础缺失率 | 边缘额外缺失率上限 | 邻域混合权重 |
|---|---:|---:|---:|---:|---:|---:|
| mild | 0.18 mm | 0.05 mm | 0.10 mm | 0.5% | 4% | 18% |
| moderate | 0.40 mm | 0.10 mm | 0.25 mm | 2% | 18% | 50% |
| strong | 0.80 mm | 0.20 mm | 0.50 mm | 6% | 40% | 85% |

参数用于压力测试，未经真实 D435i 标定。每档同时改变多个因素，不能单独归因于某一项。模型还包括 RGB 高斯模糊、像素噪声和曝光变化，见 [sensor_noise.py](../sensor_noise.py)。不模拟完整双目匹配或真实材质反射。

## 复现与评分

```powershell
.\.venv\Scripts\python.exe -m vision.noise_sweep --repeats 5 --seed 2026
.\.venv\Scripts\python.exe -m vision.noise_report
```

结果位于 `outputs/noise/`，用浏览器打开 `report.html` 可切换算法和样件。逐帧数据在 `trials.csv`，汇总在 `summary.csv`。若模型和相机都没有改变，可在第一条命令加 `--cached` 复用干净帧。

- 固定抓取位，3 个 STL 各旋转 36 次。无噪声每个角度只评估一次。其余各档每个角度重复 5 次。两种算法使用完全相同的带噪帧，重复视角不代表独立实物。
- 取同角度微孔件与完好件的理想深度差大于 1 mm 的像素作为参考孔位置，仅用于评分。只有判为小凹陷、检测框不超过 10×10 像素且与参考孔相交，才计入 localized。这是粗定位指标，未测量孔径。
- pass 表示放行，reject 表示直接拒收，review 表示送复核。unreliable 为 review 中无法对齐、覆盖不足等情形，不能算作检出。完好件误报凹陷数为 review + reject − unreliable。

## 本次运行记录

[交互报告](results/noise_report.html) · [逐帧结果](results/noise_trials.csv)

在 GitHub 打开交互报告后，点击 Download raw file 保存到本地，使用浏览器打开即可离线切换样件、噪声强度和算法。

[汇总 CSV](results/noise_summary.csv) 使用噪声种子 2026、每角度 5 次的设置。中度噪声下，原算法在 180 张完好件图上均产生凹陷误报，微孔件的异常框也未通过定位标准。启用邻域去噪后，完好件误报 5/180，微孔件定位 164/180，另有 4 次送复核但未准确定位、12 次放行。轻度噪声下，去噪使微孔定位从 180 次降至 178 次，说明去噪也可能消除小缺陷信号。强噪声下三个模型均因表面对齐不可靠而全部转复核。
