QT       += core gui concurrent

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets
QMAKE_PROJECT_DEPTH = 0

CONFIG += c++17

# 设置UTF-8编码
# /utf-8 等同于 /source-charset:utf-8 /execution-charset:utf-8
QMAKE_CXXFLAGS += /utf-8

# 抑制第三方头文件（如 MvCameraControl.h）的编码警告 C4828
# 这是因为第三方库文件可能包含特殊字符，但不影响功能
QMAKE_CXXFLAGS += /wd4828

# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    Keyboard/NumberKeyboard.cpp \
    PixelToRobotMapper.cpp \
    YOLOClass/configmanager.cpp \
    YOLOClass/dataprocessor.cpp \
    YOLOClass/dlprocessor.cpp \
    YOLOClass/yoloprocessorort.cpp \
    VisualCaculate.cpp \
    blockdialog.cpp \
    camerar.cpp \
    camerathread.cpp \
    carshhandler.cpp \
    communicationjson.cpp \
    communicator.cpp \
    communication_thread.cpp \
    dialogeditormanager.cpp \
    main.cpp \
    mainwindow.cpp \
    mygraphicsview.cpp \
    numberkeyboarddialog.cpp \
    scara_robot_enhanced.cpp \
    trajectorysender.cpp \
    visionner.cpp \
    yolo_onnx.cpp

HEADERS += \
    Keyboard/NumberKeyboard.h \
    MyGraphicsView.h \
    NumberKeyboardDialog.h \
    PixelToRobotMapper.h \
    YOLOClass/configmanager.h \
    YOLOClass/dataprocessor.h \
    YOLOClass/DLProcessor.h \
    YOLOClass/YOLOProcessorORT.h \
    VisualCaculate.h \
    blockdialog.h \
    camerar.h \
    camerathread.h \
    carshhandler.h \
    communicationjson.h \
    communicator.h \
    communication_thread.h \
    dialogeditormanager.h \
    mainwindow.h \
    public_macro.h \
    scara_robot_enhanced.h \
    trajectorysender.h \
    visionner.h \
    yolo_onnx.h

FORMS += \
    mainwindow.ui
LIBS += -lUser32
RESOURCES += \
    Resources/Image.qrc


# Dependencies can be set in the Qt Creator build environment or as qmake arguments.
!win32-msvc*: error("This project uses Windows SDK and MSVC libraries; choose a Windows x64 MSVC kit.")
isEmpty(OPENCV_ROOT): OPENCV_ROOT = $$(OPENCV_ROOT)
isEmpty(ONNXRUNTIME_ROOT): ONNXRUNTIME_ROOT = $$(ONNXRUNTIME_ROOT)
isEmpty(MVS_INCLUDE_DIR): MVS_INCLUDE_DIR = $$(MVS_INCLUDE_DIR)
isEmpty(MVS_LIB_DIR): MVS_LIB_DIR = $$(MVS_LIB_DIR)
isEmpty(MVS_WRAPPER_DIR): MVS_WRAPPER_DIR = $$(MVS_WRAPPER_DIR)
isEmpty(OPENCV_LIB_DIR): OPENCV_LIB_DIR = $$OPENCV_ROOT/x64/vc16/lib
isEmpty(OPENCV_WORLD): OPENCV_WORLD = opencv_world4120
!exists($$OPENCV_ROOT/include/opencv2/core.hpp): error("Set OPENCV_ROOT to the OpenCV build directory containing include/opencv2.")
!exists($$ONNXRUNTIME_ROOT/include/onnxruntime_cxx_api.h): error("Set ONNXRUNTIME_ROOT to the x64 SDK root.")
!exists($$MVS_INCLUDE_DIR/MvCameraControl.h): error("Set MVS_INCLUDE_DIR to the MVS SDK header directory.")
!exists($$MVS_LIB_DIR/MvCameraControl.lib): error("Set MVS_LIB_DIR to the MVS x64 import library directory.")
!exists($$MVS_WRAPPER_DIR/MvCamera.cpp): error("Set MVS_WRAPPER_DIR to the MVS sample directory containing MvCamera.{h,cpp}.")
INCLUDEPATH += $$quote($$OPENCV_ROOT/include) $$quote($$ONNXRUNTIME_ROOT/include) $$quote($$MVS_INCLUDE_DIR) $$quote($$MVS_WRAPPER_DIR)
CONFIG(debug, debug|release): OPENCV_WORLD = $${OPENCV_WORLD}d
LIBS += $$quote($$OPENCV_LIB_DIR/$${OPENCV_WORLD}.lib) $$quote($$ONNXRUNTIME_ROOT/lib/onnxruntime.lib) $$quote($$MVS_LIB_DIR/MvCameraControl.lib) -lws2_32
SOURCES += $$quote($$MVS_WRAPPER_DIR/MvCamera.cpp)
HEADERS += $$quote($$MVS_WRAPPER_DIR/MvCamera.h)
DEFINES += PROJECT_SOURCE_PATH=\\\"$$PWD\\\" PROJECT_ROOT=\\\"$$PWD\\\"

# Optional team's custom segmentation integration. See BUILD.md.
isEmpty(SEGMENTATION_ROOT): SEGMENTATION_ROOT = $$(SEGMENTATION_ROOT)
!isEmpty(SEGMENTATION_ROOT) {
    !exists($$SEGMENTATION_ROOT/YOLOSegmentORT.h): error("Expected YOLOSegmentORT.h in SEGMENTATION_ROOT.")
    DEFINES += SCARA_WITH_SEGMENTATION
    INCLUDEPATH += $$quote($$SEGMENTATION_ROOT)
    SOURCES += $$quote($$SEGMENTATION_ROOT/yolosegmentort.cpp)
    HEADERS += $$quote($$SEGMENTATION_ROOT/YOLOSegmentORT.h)
}
