# 第三方模型来源与本地修改说明

## 第三方模型

- **Franka Panda 机械臂与 RealSense D435i 相机**  
  来自 Google DeepMind [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/fb36886b3023db08c198264e1e9956ab202c3e3b)（固定提交 `fb36886b3023db08c198264e1e9956ab202c3e3b`）。两套模型的 Apache-2.0 许可证分别保留在 `models/franka_emika_panda/LICENSE` 与 `models/realsense_d435i/LICENSE`。
- **Franka 手部 D435/D435i 腕部支架**  
  `models/franka_camera_mount/mount_sim.stl` 基于 Franka 官方发布的 [RealSenseD435_Camera_Mount.stl](https://franka.de/hubfs/RealSenseD435_Camera_Mount.stl) 以约 0.18 mm 网格间距简化生成，保留安装孔与外形轮廓。原始支架的毫米尺寸在 MJCF 中按 `0.001` 缩放为米，安装位姿参照官方 [Camera Mount 安装指南](https://franka.de/hubfs/Setup%20Guide%20for%20Camera%20Mount%20on%20Franka%20Robots_1.1_EN.pdf?hsLang=en)。

## 本地修改与自建模型

- `models/franka_emika_panda/panda_wrist.xml`：在原始 `panda.xml`（保持未修改）基础上，于 `hand` 坐标系挂载腕部支架、`d435i.xml` 相机外壳与 `wrist_rgb` 光心，并为 5 个指垫碰撞盒补充橡胶防滑接触参数（`condim="4"`、`friction="1.5 0.03 0.002"`）。
- `models/conveyor.xml`：项目自建的 49 滚筒速度电机驱动输送线 MJCF 模型。
- `models/nema17_front_endcap/`：项目自建的 NEMA 17 电机前端盖 MJCF 模型、视觉网格及 24 个凸包碰撞网格资产。
