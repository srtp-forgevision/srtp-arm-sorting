# 第三方模型来源

Franka Panda 机械臂和 RealSense D435i 模型来自 Google DeepMind MuJoCo Menagerie，固定使用提交 `fb36886b3023db08c198264e1e9956ab202c3e3b`。两套模型的 Apache-2.0 许可分别保留在对应目录的 `LICENSE` 文件中。[模型库](https://github.com/google-deepmind/mujoco_menagerie/tree/fb36886b3023db08c198264e1e9956ab202c3e3b)

`models/franka_emika_panda/panda_wrist.xml` 在上游 Panda 模型基础上增加腕部支架、D435i 装配和 RGB 相机光心，原始模型保留在 `panda.xml`。

`models/franka_camera_mount/mount_sim.stl` 根据 Franka 官方发布的 `RealSenseD435_Camera_Mount.stl` 简化生成，以约 0.18 mm 的网格间距降低几何复杂度。原始支架的毫米尺寸在 MJCF 中按 0.001 缩放为米，安装位置参照厂商图纸。[原始支架 STL](https://franka.de/hubfs/RealSenseD435_Camera_Mount.stl) · [安装指南](https://franka.de/hubfs/Setup%20Guide%20for%20Camera%20Mount%20on%20Franka%20Robots_1.1_EN.pdf?hsLang=en)
