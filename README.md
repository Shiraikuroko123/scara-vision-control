# SCARA 视觉测量与多轴运动控制

武汉大学电子信息工程本科毕业设计，谌章伟，2026 年。项目采用 C++17、Qt Widgets 与 OpenCV 开发上位机，将工业相机采集到的测量点转换为机械平面坐标，生成 SCARA 运动轨迹，并根据控制器反馈组织轨迹分包发送与重发。

**[交互展示与实机视频](https://shiraikuroko123.github.io/scara-vision-control/) · [毕业论文](docs/media/thesis.pdf) · [答辩幻灯片](docs/media/defense.pdf) · [含视频的答辩 PPTX](https://github.com/Shiraikuroko123/scara-vision-control/releases/download/v1.0/scara-defense.pptx)**

[![答辩录像中的 SCARA 机械臂实验台](docs/media/poster.jpg)](https://shiraikuroko123.github.io/scara-vision-control/)

## 从图像到运动指令

1. 相机采集。Qt 上位机获取图像，对规则零件提取中心和姿态。论文另列出使用 YOLO11-OBB 检测方向性缺陷的实验。
2. 坐标标定。由九组像素坐标与机械平面坐标拟合二维仿射变换，利用残差检查各点的映射偏差。[坐标映射源码](src/PixelToRobotMapper.cpp)
3. 运动规划。在工作空间与关节约束下执行正逆运动学计算，生成直线或圆弧路径。[运动规划源码](src/scara_robot_enhanced.cpp)
4. 通信执行。上位机分包下发轨迹，根据控制器状态字处理握手、异常重发及终点反馈。[发送逻辑](src/trajectorysender.cpp) · [通信线程](src/communication_thread.cpp)

## 如何理解实验结果

论文表 7.3 记录的约 **0.081 mm/像素**是该平面标定条件下仿射矩阵的主尺度项。表 7.10 的约 **5 ms** 是上位机轮询控制器状态的周期。末端绝对定位误差、重复定位精度和长期运行稳定性仍需单独测量。展示页提供了交互式标定示意和答辩录像，可分别查看映射原理与实验台的实际运行。

## 工程与资料

- [Qt 工程](src/SCARA_IK.pro) 和 [Windows 构建说明](src/BUILD.md)。相机访问、视觉推理与设备通信各自需要相应的 SDK、模型或硬件。
- [公开版论文 PDF](docs/media/thesis.pdf) 保留正文、图表和参考文献，已移除学号与行政签字页。
- [16 页答辩幻灯片](docs/media/defense.pdf) 与 [原速实机演示](docs/media/demo.mp4)。可编辑的 PPTX 在 [v1.0 发布页](https://github.com/Shiraikuroko123/scara-vision-control/releases/tag/v1.0)。
- `docs/` 为 GitHub Pages 站点，使用静态 HTML、CSS 和 JavaScript。可在仓库根目录运行 `python -m http.server 8000 --directory docs`，然后打开 `http://localhost:8000/`。
