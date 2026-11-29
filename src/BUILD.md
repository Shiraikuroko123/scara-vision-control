# 上位机源码与构建

[SCARA_IK.pro](SCARA_IK.pro) 是 Qt Creator 的 qmake 工程入口。开发环境为 Windows x64、C++17 和 Qt Widgets 5.15.2，套件为 MSVC 2019 x64。工程通过 Winsock 与本地控制服务交换寄存器数据。

## 源码导航

| 环节 | 入口 |
| --- | --- |
| 九点标定、二维仿射拟合与毫米残差 | [mainwindow.cpp](mainwindow.cpp)、[PixelToRobotMapper.cpp](PixelToRobotMapper.cpp) |
| 相机采集与几何测量 | [camerar.cpp](camerar.cpp)、[visionner.cpp](visionner.cpp)、[VisualCaculate.cpp](VisualCaculate.cpp) |
| 关节正逆解、工作空间检查、直线与圆弧规划 | [scara_robot_enhanced.cpp](scara_robot_enhanced.cpp) |
| 轨迹分包、重发和状态反馈 | [trajectorysender.cpp](trajectorysender.cpp)、[communication_thread.cpp](communication_thread.cpp) |
| 界面、控件与系统集成 | [mainwindow.ui](mainwindow.ui)、[mainwindow.cpp](mainwindow.cpp) |

## Windows 本地构建

安装 Qt 5.15.2 的 `msvc2019_64` 套件、兼容的 MSVC x64 工具链、[OpenCV](https://opencv.org/releases/) 4.12.0 的 Windows 构建、[ONNX Runtime](https://github.com/microsoft/onnxruntime/releases/tag/v1.24.3) 1.24.3 的 Windows x64 C/C++ CPU 开发包，以及海康机器人 MVS 相机 SDK 和配套 C++ 样例。所有库均使用 64 位版本。

在 Qt Creator 的构建环境或 x64 Native Tools 命令行设置下表中的变量，值指向解压或安装后的本机目录。qmake 也接受同名的 `NAME=value` 参数。

| 变量 | 目录中应有的文件 |
| --- | --- |
| `OPENCV_ROOT` | `include/opencv2/core.hpp`、`x64/vc16/lib/opencv_world4120.lib` |
| `ONNXRUNTIME_ROOT` | `include/onnxruntime_cxx_api.h`、`lib/onnxruntime.lib` |
| `MVS_INCLUDE_DIR` | `MvCameraControl.h` |
| `MVS_LIB_DIR` | 64 位 `MvCameraControl.lib` |
| `MVS_WRAPPER_DIR` | MVS C++ 客户端样例中的 `MvCamera.h`、`MvCamera.cpp`，封装类为 `CMvCamera` |

OpenCV 库布局不同时，使用 qmake 参数 `OPENCV_LIB_DIR=…` 指向 `.lib` 目录。`OPENCV_WORLD` 可指定与本机版本匹配的库名，如 `opencv_world4120`。Debug 配置会自动加 `d` 后缀。

打开 `src/SCARA_IK.pro`，选中 MSVC x64 套件，使用影子构建生成 Release 程序。也可以从仓库根目录在已配置 Qt 和 MSVC 的 `cmd.exe` 中运行：

```bat
mkdir build-scara
cd build-scara
qmake ..\src\SCARA_IK.pro CONFIG+=release CONFIG-=debug
nmake release
```

启动时需能从程序目录或 `PATH` 找到对应的 Qt、OpenCV、ONNX Runtime 和 MVS DLL。Qt 的部署工具可运行 `windeployqt release\SCARA_IK.exe`。相机采集还依赖已安装的设备驱动。控制器通信依赖符合工程寄存器协议的本地 UDP 服务，默认终点为 `127.0.0.1:13500`。仓库提供上位机工程，接口对接需要与现场控制器配套的软件。

## 可选实验配置

默认构建启用几何测量、标定、轨迹规划和控制器通信。原工程的定制实例分割后处理署名 VisualRobot Team。拥有该模块时，可向 qmake 传入 `SEGMENTATION_ROOT`，该目录应包含 `YOLOSegmentORT.h` 和 `yolosegmentort.cpp`。启动程序前设置 `SCARA_MODEL_PATH` 指向与该处理器匹配的 ONNX 分割权重，并设置 `SCARA_LABELS_PATH` 指向每行一个类别的文本文件。标签的默认值为 [labels/class_labels.txt](labels/class_labels.txt)。未配置分割模块时，涉及分割的操作会给出日志提示。

[models/pixel_to_robot.yaml](models/pixel_to_robot.yaml) 保存论文实验使用的二维仿射矩阵。更换相机安装位置、分辨率或工作平面后，应重新采集像素与机械坐标的对应点。数字输入控件使用一个 Qt Widgets 实现替换了原工程的第三方键盘组件。OpenCV、ONNX Runtime、相机 SDK、样例封装和训练权重分别由相应提供方分发。
