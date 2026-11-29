#define NOMINMAX
// --- Warehouse File
#include <algorithm>
#include <QDebug>
#include <QGraphicsScene>
#include <QGraphicsPathItem>
#include <QPainterPath>
#include <QGraphicsLineItem>
#include <QMouseEvent>
#include <QPen>
#include <QBrush>
#include <QStatusBar>
#include <QTimer>
#include <QDialogButtonBox>
#include <QDir>
#include <QFormLayout>
#include <QFileDialog>
#include <algorithm>
#include <QGraphicsTextItem>
#include <cmath>
#include <QGraphicsEllipseItem>
#include <QGraphicsLineItem>
#include <QTransform>
#include <QtGlobal>
#include <vector>
#include <QList>
#include <QCheckBox>
#include <QThread>
#include <memory>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QFileDialog>
#include <QFile>
#include <QIODevice>
#include <QMessageBox>
#include <QImage>
#include <QPixmap>
#include <QtConcurrent/QtConcurrent>
#include <QFuture>
#include <QFutureWatcher>
#include <QPainterPathStroker>
#include <QApplication>
#include <QtConcurrent/QtConcurrent>
#include <QFuture>
#include <QFutureWatcher>
#include <QApplication>


// ---- Head File  ----
#include "mainwindow.h"
#include "dialogeditormanager.h"
#include "ui_mainwindow.h"
#include "public_macro.h"
#include "communication_thread.h"
#include "trajectorysender.h"
#include "VisualCaculate.h"
#include "blockdialog.h"


MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow)
{
    ui->setupUi(this);
    qRegisterMetaType<Log_color>("Log_color");   //// ---- 保证CameraThread showlog 打印不出错(之前显示不知道Log_color 是什么类型);
    connect(ui->BtnPathend, &QPushButton::clicked, this, &MainWindow::BtnPathend_Clicked);                      // 结束按钮 -- 打印数据 -- 清空直线规划状态
    connect(ui->PoseToJoints, &QPushButton::clicked, this, &MainWindow::PoseToJoints_Clicked);                  // 关节姿态逆解
    connect(ui->ClearPos, &QPushButton::clicked, this, &MainWindow::ClearPos_Clicked);                          // 轨迹清空 -- 清空关节运行轨迹
    connect(ui->PointClear, &QPushButton::clicked, this, &MainWindow::PointClear_Clicked);                      // 点位清空 -- 清空点位
    connect(ui->Jrke, &QPushButton::clicked, this, &MainWindow::Jrke_Clicked);                                  // 安全检测
    connect(ui->DeleteJrke, &QPushButton::clicked, this, &MainWindow::DeleteJrke_Clicked);                      // 安全检测取消
    connect(ui->BtnModeCheck, &QPushButton::clicked, this, &MainWindow::BtnModeCheck_Clicked);                  // 运行模式 -- 取料 / 随动
    connect(ui->Enlarge, &QPushButton::clicked, this, &MainWindow::Enlarge_Clicked);                            // 增大
    connect(ui->BtnLineDraw, &QPushButton::clicked, this, &MainWindow::BtnLineDraw_Clicked);                    // 直线规划
    connect(ui->Reduce, &QPushButton::clicked, this, &MainWindow::Reduce_Clicked);                              // 减小
    connect(ui->GetPos, &QPushButton::clicked, this, &MainWindow::GetPos_Clicked);                              // 减小
    connect(ui->BtnCameraConfig, &QPushButton::clicked, this, &MainWindow::BthCameraConfig_clicked);            // 减小
    connect(ui->Block, &QPushButton::clicked, this, &MainWindow::BthBlock_clicked);            // 减小
    connect(ui->DeleteBlock, &QPushButton::clicked, this, &MainWindow::BthDeleteBlock_clicked);
    connect(ui->SavePath, &QPushButton::clicked, this, &MainWindow::SavePath_Clicked);                          // 保存路径
    connect(ui->OpenPath, &QPushButton::clicked, this, &MainWindow::OpenPath_Clicked);                          // 减小
    connect(ui->PointgraphicsView, &MyGraphicsView::contextDrawRequested,
            this, &MainWindow::onContextDrawRequested); // 右键DRAW按钮
    connect(ui->PointgraphicsView, &MyGraphicsView::contextDeleteRequested,
            this, &MainWindow::onContextDeleteRequested); // 右键DELETE按钮

    // --- 相机部分 ---
    int ret;
    QString msg;
    ret = InitCamerar();
    if (ret != AC_OK)
    {
        msg = tr("相机初始化失败");
        ShowLog(msg,log_color_green);
    }
    else
    {
        ShowLog(tr("相机初始化成功"), log_color_green);
    }
    connect(ui->BtnConnectCamera, &QPushButton::clicked,
            this, &MainWindow::BtnConnectCamera_clicked);       // 连接相机
    connect(ui->BtnContinousImg, &QPushButton::clicked,
            this, &MainWindow::BtnContinousImg_clicked);        // 连续采集
    connect(ui->BtnStart, &QPushButton::clicked,
            this, &MainWindow::BtnStart_clicked);        // 启动
    connect(ui->BtnStop, &QPushButton::clicked,
            this, &MainWindow::BtnStop_clicked);        // 启动

    // --- 标定部分 ---
    connect(m_visionner, &Visionner::ninePixelPointsReady,
            this, &MainWindow::onNinePixelPointsReady);
    // 初始化YOLO分割模型 --- HS
#ifdef SCARA_WITH_SEGMENTATION
    m_yoloProcessor = new YOLOSegmentORT(this);
#endif
    InitYOLO();

    // 初始化视觉计算模块
    m_visualCaculate = new VisualCaculate();

    // 初始化 YOLO 模型
    connect(ui->selectImageButton, &QPushButton::clicked, this, &MainWindow::onSelectImageButtonClicked); // 选择图片
    connect(ui->WDTensor, &QPushButton::clicked, this, &MainWindow::YOLOModelInference);                  // YOLO推理
    connect(ui->WDAngle, &QPushButton::clicked, this, &MainWindow::Anglecaculate);                        // YOLO推理

    // 初始化系统配置
    System_Config();
    // 先加载UI控件值（不发送到主机，因为通信器还未初始化）
    if (m_config != nullptr && ui->ModeCheck != nullptr)
    {
        int savedMode = m_config->value("WorkMode/Index", 0).toInt();
        ui->ModeCheck->setCurrentIndex(savedMode);
    }

    m_tablescene = new QGraphicsScene(this);
    ui->PointgraphicsView->setScene(m_tablescene);
    ui->PointgraphicsView->setRenderHint(QPainter::Antialiasing);
    ui->PointgraphicsView->setInteractive(true); // 允许接收鼠标事件
    ui->PointgraphicsView->viewport()->installEventFilter(this);
    ui->PointgraphicsView->scale(1, -1);
    // 连接场景坐标移动信号
    connect(ui->PointgraphicsView, &MyGraphicsView::sceneMouseMoved,
            this, &MainWindow::onSceneMouseMoved);

    // 设置场景边界并绘制数轴
    m_tablescene->setSceneRect(kAxisXMin, kAxisYMin, kAxisXMax - kAxisXMin, kAxisYMax - kAxisYMin);
    drawAxes();  // 绘制数轴
    Draw_Grid(); // 绘制网格背景

    // 浮动坐标标签
    m_coordTextItem = m_tablescene->addText("");
    m_coordTextItem->setDefaultTextColor(QColor(40, 40, 40));
    m_coordTextItem->setZValue(10);
    // 坐标标签不随视图缩放/翻转变化，避免文字镜像
    m_coordTextItem->setFlag(QGraphicsItem::ItemIgnoresTransformations);
    ShowLog("欢迎来到SCARA机械手系统", log_color_green);
    ui->L1Value->setValue(325);
    ui->L2Value->setValue(275);
    ui->J1Angle->setValue(128);
    ui->J2Angle->setValue(145);

    // 根据默认参数绘制完整工作区间
    drawWorkspaceArcs(ui->L1Value->value(), ui->L2Value->value());

    // 键盘初始化
    qApp->installEventFilter(this);
    connect(qApp, &QApplication::focusChanged, this, &MainWindow::FocusChanged);
    m_numberKeyboardDialog = new AeaQt::NumberKeyboardDialog(this);
    m_numberKeyboardDialog->hide(); // 初始时隐藏
    // 初始化键盘屏蔽列表，屏蔽 ui->J1
    addKeyboardBlockedWidget(ui->J1);
    addKeyboardBlockedWidget(ui->J2);
    addKeyboardBlockedWidget(ui->J3);
    addKeyboardBlockedWidget(ui->J4);
    addKeyboardBlockedWidget(ui->S_X);
    addKeyboardBlockedWidget(ui->S_Y);
    // 自定义键盘是全局使用的，因此在这里集中建立生命周期钩子：
    //  1. aboutToShow：记录当前目标控件，允许后续 focusChanged 直接复用。
    //  2. aboutToHide：短暂设置抑制标志，避免关闭瞬间又因焦点回流而自动弹起。
    connect(m_numberKeyboardDialog, &AeaQt::NumberKeyboardDialog::aboutToShow,
            this, [this]()
            {
                m_lastKeyboardTarget = m_numberKeyboardDialog->getTargetWidget();
                m_suppressKeyboardFocus = false; });
    connect(m_numberKeyboardDialog, &AeaQt::NumberKeyboardDialog::aboutToHide,
            this, [this]()
            {
                m_suppressKeyboardFocus = true;
                QTimer::singleShot(0, this, [this]()
                {
                    m_suppressKeyboardFocus = false;
                    m_lastKeyboardTarget.clear();
                }); });
    // 通信初始化 --
    ret = InitCommunicator();
    if (ret != AC_OK)
    {
        msg = tr("通信器初始化失败");
        ShowLog(msg, log_color_green);
    }
    else
    {
        // 通信器初始化成功后，加载并发送工作模式配置
        loadWorkModeConfig();

        // 设置通信器到线程（如果线程已创建）
        if (m_commThread != nullptr)
        {
            m_commThread->setCommunicator(m_communicator);
        }
        // 设置通信器到轨迹发送器（如果已创建）
        if (m_trajectorySender != nullptr)
        {
            m_trajectorySender->setCommunicator(m_communicator);
        }
    }
    this->setWindowFlags(Qt::FramelessWindowHint);

    // 创建通信线程（替代定时器）
    // 注意：通信器可能还未初始化，稍后在InitCommunicator后设置
    m_commThread = new CommunicationThread(this);
    if (m_communicator != nullptr)
    {
        m_commThread->setCommunicator(m_communicator);
    }

    // m_commThread->setJsonFilePath();
    
    // 创建轨迹发送器
    m_trajectorySender = new TrajectorySender(this);      /// --- 初始化轨迹对象
    m_trajectorySender->setCommunicator(m_communicator); /// --- 规定同一对象
    m_trajectorySender->setCommunicationThread(m_commThread);  /// --- 规定同一通信线程
    
    // 连接轨迹发送器信号到MainWindow槽
    connect(m_trajectorySender, &TrajectorySender::logMessage, this, &MainWindow::ShowLog);
    connect(m_trajectorySender, &TrajectorySender::logDataList, this, &MainWindow::ShowLogList);
    connect(m_trajectorySender, &TrajectorySender::logJointData, this, &MainWindow::logJointPacketDegrees);
    
    // 设置轨迹发送器到通信线程
    m_commThread->setTrajectorySender(m_trajectorySender);
    
    // 连接线程信号到MainWindow槽 --- 目前现在轨迹线程已经分离 --- 只有UI更新方法
    connect(m_commThread, &CommunicationThread::updateJointAngles, this, &MainWindow::onUpdateJointAngles);
    connect(m_commThread, &CommunicationThread::updateWorldCoords, this, &MainWindow::onUpdateWorldCoords);
    connect(m_commThread, &CommunicationThread::updateRealtimeTrajectory, this, &MainWindow::drawRealtimeTrajectoryPoint);
    connect(m_commThread, &CommunicationThread::updateJointAndWorld, this, &MainWindow::onUpdateJointAndWorld);
    connect(m_commThread, &CommunicationThread::logMessage, this, &MainWindow::ShowLog);
    connect(m_commThread, &CommunicationThread::resendingStateChanged, this, &MainWindow::onResendingStateChanged);
    connect(m_commThread, &CommunicationThread::updatePredictedData, this, &MainWindow::onUpdatePredictedData);

    // 启动通信线程
    m_commThread->start();
    // 机器人线程
    InitRobot();

    // -- 初始化相机 --

    // -- 初始化 视觉标定 --
    m_visionner = new Visionner(this);

    // 连接Visionner信号
    connect(m_visionner, &Visionner::ShowLog, this,
            [this](const QString& message, const QString& color) {
                // 将Visionner的颜色字符串转换为Log_color
                Log_color logColor = log_color_green;
                if (color == "red") logColor = log_color_red;
                else if (color == "blue") logColor = log_color_blue;
                else if (color == "black") logColor = log_color_black;
                ShowLog("[Visionner] " + message, logColor);
            });

    connect(m_visionner, &Visionner::processingCompleted,
            this, &MainWindow::onVisionnerProcessingCompleted);

    connect(m_visionner, &Visionner::circleDetected,
            this, &MainWindow::onVisionnerCircleDetected);

    connect(ui->BtnNineCalibTest, &QPushButton::clicked,
            this, &MainWindow::onNineCalibrationTestClicked);           // 九点标定测试
    
    // 使用工作路径（应用程序目录）加载像素到机械坐标映射文件
    QString execDir = QCoreApplication::applicationDirPath();
    QDir appDir(execDir);
    QString filePath = appDir.filePath("CameraParam/PixelCoord/pixel_to_robot.yaml");
    ShowLog(tr("filePath : %1").arg(filePath),log_color_green);
    // 确保目录存在
    QFileInfo fileInfo(filePath);
    QDir dir = fileInfo.absoluteDir();
    if (!dir.exists())
    {
        if (!dir.mkpath("."))
        {
            ShowLog(tr("无法创建目录: %1").arg(dir.absolutePath()), log_color_red);
            m_px2rb.valid = false;
            return;
        }
    }

    // 仿射文件读取 - 加载到 m_px2rb
    QString err;
    if (!QFile::exists(filePath))
    {
        ShowLog(tr("映射文件不存在，应该是首次运行或尚未标定"), log_color_blue);
        m_px2rb.valid = false;
    }
    else
    {
        if (!PixelToRobotMapper::loadAffineFromYaml(filePath, &m_px2rb, &err))
        {
            ShowLog(tr("yaml文件加载失败: %1").arg(err), log_color_red);
            m_px2rb.valid = false;
        }
        else if (m_px2rb.valid)
        {
            ShowLog(tr("像素到机械坐标映射已成功加载"), log_color_green);
        }
        else
        {
            ShowLog(tr("仿射矩阵无效: %1").arg(err), log_color_red);
        }
    }
}

void MainWindow::System_Config()
{
    QString execDir = QCoreApplication::applicationDirPath();
    QString configPath = execDir + CONFIG_FILE_PATH;

    // 确保配置文件目录存在
    QDir configDir = QFileInfo(configPath).absoluteDir();
    if (!configDir.exists())
    {
        configDir.mkpath(".");
    }

    m_config = new QSettings(configPath, QSettings::IniFormat);
    m_config->setIniCodec(QTextCodec::codecForName("UTF-8"));
}

void MainWindow::loadWorkModeConfig()
{
    if (m_config == nullptr)
    {
        return;
    }

    // 从配置文件读取工作模式
    m_modeCheck = m_config->value("WorkMode/Index", 0).toInt(); // 默认值为0

    // 设置到UI控件（无论通信器是否初始化都要设置）
    if (ui->ModeCheck != nullptr)
    {
        ui->ModeCheck->setCurrentIndex(m_modeCheck);
    }

    // 发送到主机（如果通信器已初始化）
    if (m_communicator != nullptr)
    {
        if (m_communicator->WriteCom(Communicator::Work_Mode, static_cast<quint16>(m_modeCheck)) == AC_OK)
        {
            ShowLog(QString("已加载并发送工作模式: %1").arg(m_modeCheck), log_color_green);
        }
        else
        {
            ShowLog(QString("已加载工作模式: %1，但发送到主机失败").arg(m_modeCheck), log_color_red);
        }
    }

    // 加载屏蔽圆参数（只加载参数，不绘制，因为此时场景可能还没初始化）
    loadBlockCirclesConfig(false);
}

void MainWindow::loadBlockCirclesConfig(bool drawCircles)
{
    if (m_config == nullptr)
    {
        // 配置未初始化，清空系统值
        m_hasBlockCircles = false;
        m_blockCircleCenter1 = QPointF(0.0, 0.0);
        m_blockCircleCenter2 = QPointF(0.0, 0.0);
        m_blockCircleRadius = 0.0;
        return;
    }

    // 检查是否存在屏蔽圆配置
    bool hasConfig = m_config->contains("BlockCircles/HasBlockCircles");
    if (!hasConfig)
    {
        // 如果配置不存在，清空系统值
        m_hasBlockCircles = false;
        m_blockCircleCenter1 = QPointF(0.0, 0.0);
        m_blockCircleCenter2 = QPointF(0.0, 0.0);
        m_blockCircleRadius = 0.0;
        return;
    }

    // 读取屏蔽圆参数
    bool hasBlockCircles = m_config->value("BlockCircles/HasBlockCircles", false).toBool();
    if (!hasBlockCircles)
    {
        // 配置标志为 false，清空系统值
        m_hasBlockCircles = false;
        m_blockCircleCenter1 = QPointF(0.0, 0.0);
        m_blockCircleCenter2 = QPointF(0.0, 0.0);
        m_blockCircleRadius = 0.0;
        return;
    }

    // 读取圆心1坐标
    double center1X = m_config->value("BlockCircles/Center1X", 0.0).toDouble();
    double center1Y = m_config->value("BlockCircles/Center1Y", 0.0).toDouble();
    m_blockCircleCenter1 = QPointF(center1X, center1Y);

    // 读取圆心2坐标
    double center2X = m_config->value("BlockCircles/Center2X", 0.0).toDouble();
    double center2Y = m_config->value("BlockCircles/Center2Y", 0.0).toDouble();
    m_blockCircleCenter2 = QPointF(center2X, center2Y);

    // 读取半径
    m_blockCircleRadius = m_config->value("BlockCircles/Radius", 0.0).toDouble();

    // 验证参数有效性
    if (m_blockCircleRadius > 0.0)
    {
        m_hasBlockCircles = true;
        // 如果需要绘制且场景已初始化，则绘制
        if (drawCircles && m_tablescene != nullptr)
        {
            // 绘制障碍物圆
            drawBlockCircles();
            ShowLog(QString("已加载屏蔽圆参数：圆心1(%1, %2)，圆心2(%3, %4)，半径%5")
                    .arg(m_blockCircleCenter1.x()).arg(m_blockCircleCenter1.y())
                    .arg(m_blockCircleCenter2.x()).arg(m_blockCircleCenter2.y())
                    .arg(m_blockCircleRadius), log_color_green);
        }
    }
    else
    {
        // 半径无效，清空系统值
        m_hasBlockCircles = false;
        m_blockCircleCenter1 = QPointF(0.0, 0.0);
        m_blockCircleCenter2 = QPointF(0.0, 0.0);
        m_blockCircleRadius = 0.0;
    }
}

void MainWindow::saveBlockCirclesConfig()
{
    if (m_config == nullptr)
    {
        return;
    }

    // 保存屏蔽圆参数
    m_config->setValue("BlockCircles/HasBlockCircles", m_hasBlockCircles);
    
    if (m_hasBlockCircles)
    {
        m_config->setValue("BlockCircles/Center1X", m_blockCircleCenter1.x());
        m_config->setValue("BlockCircles/Center1Y", m_blockCircleCenter1.y());
        m_config->setValue("BlockCircles/Center2X", m_blockCircleCenter2.x());
        m_config->setValue("BlockCircles/Center2Y", m_blockCircleCenter2.y());
        m_config->setValue("BlockCircles/Radius", m_blockCircleRadius);
    }
    else
    {
        // 如果屏蔽圆被清除，清空所有相关参数
        m_config->remove("BlockCircles/Center1X");
        m_config->remove("BlockCircles/Center1Y");
        m_config->remove("BlockCircles/Center2X");
        m_config->remove("BlockCircles/Center2Y");
        m_config->remove("BlockCircles/Radius");
    }
    
    // 立即同步到文件
    m_config->sync();
    ShowLog("屏蔽圆参数已保存到配置文件", log_color_green);
}

void MainWindow::Draw_Grid() // 背景网格绘制
{
    QPen gridPen(QColor(140, 140, 140));
    gridPen.setWidthF(0.5);
    const double majorStep = 50.0;
    for (double x = std::ceil(kAxisXMin / majorStep) * majorStep; x <= kAxisXMax; x += majorStep)
        m_tablescene->addLine(QLineF(x, kAxisYMin, x, kAxisYMax), gridPen);
    for (double y = std::ceil(kAxisYMin / majorStep) * majorStep; y <= kAxisYMax; y += majorStep)
        m_tablescene->addLine(QLineF(kAxisXMin, y, kAxisXMax, y), gridPen);
}

void MainWindow::BthCameraConfig_clicked()
{
    // 按键保护
    if (m_camerar->m_camera == nullptr)
    {
        int ret = ConnectCamera();
        if (ret != AC_OK)
        {
            ShowLog(tr("连接相机失败，请检查相机连接或驱动！"), log_color_red);
            return;
        }
        m_camerar->BMode = 0;
        ret = m_camerar->SetCameraParamEnum(Camerar::TriggerMode, m_camerar->BMode); // 调用相机接口设置值
        if (ret == AC_OK)
        {
            ShowLog(tr("已设置") + QString("为: %1").arg(m_camerar->BMode));
        }
        else
        {
            ShowLog(tr("参数设置失败"), log_color_red);
        }
        m_camerar->setMode(2);
        if(m_camerar->m_camera != nullptr)
        {
            ShowLog(tr("点击操作: 参数设置"), log_color_green);
            SetCameraParam();
        }
        else
        {
            ShowLog(tr("连接相机失败"), log_color_red);
            return ;
        }
    }
    else
    {

        ShowLog(tr("点击操作: 参数设置"), log_color_green);
        SetCameraParam();
    }
}



void MainWindow::BthBlock_clicked()
{
    // 创建障碍物设置对话框
    BlockDialog dialog(this);
    dialog.setWindowTitle("障碍物屏蔽设置");
    dialog.setWindowFlags(Qt::Dialog | Qt::WindowStaysOnTopHint | Qt::WindowTitleHint | Qt::Tool);

    // 连接信号：对话框请求当前位置时，提供 S_X 和 S_Y 的值
    connect(&dialog, &BlockDialog::requestCurrentPosition, this, [this, &dialog]() {
        double x = ui->S_X->value();
        double y = ui->S_Y->value();
        dialog.setCurrentPosition(x, y);
    });

    // 连接对话框关闭信号
    connect(&dialog, &QDialog::finished, this, [this, &dialog](int result)
            {
                // 如果用户确认并且有有效的圆形数据
                if (result == QDialog::Accepted && dialog.hasValidCircles())
                {
                    // 获取计算结果
                    m_blockCircleCenter1 = dialog.getCircleCenter1();
                    m_blockCircleCenter2 = dialog.getCircleCenter2();
                    m_blockCircleRadius = dialog.getCircleRadius();
                    
                    // 验证数据有效性
                    if (m_blockCircleRadius > 0.0 && 
                        !qIsNaN(m_blockCircleCenter1.x()) && !qIsNaN(m_blockCircleCenter1.y()) &&
                        !qIsNaN(m_blockCircleCenter2.x()) && !qIsNaN(m_blockCircleCenter2.y()) &&
                        !qIsNaN(m_blockCircleRadius) && !qIsInf(m_blockCircleRadius))
                    {
                        m_hasBlockCircles = true;

                        // 先绘制障碍物圆，确保绘制成功后再保存配置
                        drawBlockCircles();
                        
                        // 检查绘制是否成功（通过检查指针是否非空）
                        if (m_blockCircle1 != nullptr && m_blockCircle2 != nullptr)
                        {
                            // 绘制成功，保存屏蔽圆参数到配置文件
                            saveBlockCirclesConfig();

                            ShowLog(QString("障碍物圆设置成功：圆心1(%1, %2)，圆心2(%3, %4)，半径%5")
                                    .arg(m_blockCircleCenter1.x()).arg(m_blockCircleCenter1.y())
                                    .arg(m_blockCircleCenter2.x()).arg(m_blockCircleCenter2.y())
                                    .arg(m_blockCircleRadius), log_color_green);
                        }
                        else
                        {
                            // 绘制失败，不保存配置，并清空数据
                            ShowLog("障碍物圆绘制失败，未保存配置", log_color_red);
                            m_hasBlockCircles = false;
                            m_blockCircleCenter1 = QPointF(0.0, 0.0);
                            m_blockCircleCenter2 = QPointF(0.0, 0.0);
                            m_blockCircleRadius = 0.0;
                        }
                    }
                    else
                    {
                        ShowLog("障碍物圆参数无效，无法设置", log_color_red);
                        m_hasBlockCircles = false;
                        m_blockCircleCenter1 = QPointF(0.0, 0.0);
                        m_blockCircleCenter2 = QPointF(0.0, 0.0);
                        m_blockCircleRadius = 0.0;
                    }
                }
            });

    // 显示对话框
    dialog.move(700, 200);
    dialog.exec();
}

void MainWindow::BthDeleteBlock_clicked()
{
    // 清除图形显示
    clearBlockCircles();
    
    // 清空配置中的屏蔽圆参数
    if (m_config != nullptr)
    {
        // 设置标志为 false
        m_config->setValue("BlockCircles/HasBlockCircles", false);
        
        // 清空所有屏蔽圆参数
        m_config->remove("BlockCircles/Center1X");
        m_config->remove("BlockCircles/Center1Y");
        m_config->remove("BlockCircles/Center2X");
        m_config->remove("BlockCircles/Center2Y");
        m_config->remove("BlockCircles/Radius");
        
        // 立即同步到文件
        m_config->sync();
        
        ShowLog("屏蔽圆已清除，配置已清空", log_color_green);
    }
    else
    {
        ShowLog("配置文件未初始化，无法清空配置", log_color_red);
    }
}

void MainWindow::drawBlockCircles()
{
    // 检查场景是否已初始化
    if (!m_tablescene)
    {
        ShowLog("[drawBlockCircles] 错误：场景未初始化，无法绘制屏蔽圆", log_color_red);
        return;
    }

    // 检查是否有有效的屏蔽圆数据
    if (!m_hasBlockCircles || m_blockCircleRadius <= 0.0)
    {
        ShowLog("[drawBlockCircles] 警告：没有有效的屏蔽圆数据，跳过绘制", log_color_blue);
        return;
    }

    // 验证圆心和半径的有效性
    if (qIsNaN(m_blockCircleCenter1.x()) || qIsNaN(m_blockCircleCenter1.y()) ||
        qIsNaN(m_blockCircleCenter2.x()) || qIsNaN(m_blockCircleCenter2.y()) ||
        qIsNaN(m_blockCircleRadius) || qIsInf(m_blockCircleRadius))
    {
        ShowLog("[drawBlockCircles] 错误：屏蔽圆参数无效（NaN或Inf），无法绘制", log_color_red);
        // 清空无效数据
        m_hasBlockCircles = false;
        m_blockCircleCenter1 = QPointF(0.0, 0.0);
        m_blockCircleCenter2 = QPointF(0.0, 0.0);
        m_blockCircleRadius = 0.0;
        return;
    }

    // 清理旧的障碍物圆
    if (m_blockCircle1)
    {
        m_tablescene->removeItem(m_blockCircle1);
        delete m_blockCircle1;
        m_blockCircle1 = nullptr;
    }

    if (m_blockCircle2)
    {
        m_tablescene->removeItem(m_blockCircle2);
        delete m_blockCircle2;
        m_blockCircle2 = nullptr;
    }

    try
    {
        // 绘制第一个圆（红色半透明填充）
        QPen circlePen(QColor(220, 60, 60));
        circlePen.setWidthF(2.0);
        QBrush circleBrush(QColor(220, 60, 60, 100)); // 半透明红色

        // 计算圆的边界矩形
        QRectF circle1Rect(m_blockCircleCenter1.x() - m_blockCircleRadius,
                          m_blockCircleCenter1.y() - m_blockCircleRadius,
                          2 * m_blockCircleRadius,
                          2 * m_blockCircleRadius);
        
        ShowLog(QString("[drawBlockCircles] 圆1边界: x=%1, y=%2, w=%3, h=%4")
                .arg(circle1Rect.x()).arg(circle1Rect.y())
                .arg(circle1Rect.width()).arg(circle1Rect.height()), log_color_blue);
        
        m_blockCircle1 = m_tablescene->addEllipse(circle1Rect, circlePen, circleBrush);
        if (m_blockCircle1)
        {
            m_blockCircle1->setZValue(3.7); // 在其他限制区域之上
            m_blockCircle1->setVisible(true); // 确保可见
            ShowLog(QString("[drawBlockCircles] 圆1已创建，Z值=%1，可见=%2")
                    .arg(m_blockCircle1->zValue())
                    .arg(m_blockCircle1->isVisible() ? "true" : "false"), log_color_blue);
        }
        else
        {
            ShowLog("[drawBlockCircles] 错误：无法创建第一个屏蔽圆", log_color_red);
            return;
        }

        // 绘制第二个圆（镜像侧）
        QRectF circle2Rect(m_blockCircleCenter2.x() - m_blockCircleRadius,
                          m_blockCircleCenter2.y() - m_blockCircleRadius,
                          2 * m_blockCircleRadius,
                          2 * m_blockCircleRadius);
        
        ShowLog(QString("[drawBlockCircles] 圆2边界: x=%1, y=%2, w=%3, h=%4")
                .arg(circle2Rect.x()).arg(circle2Rect.y())
                .arg(circle2Rect.width()).arg(circle2Rect.height()), log_color_blue);
        
        m_blockCircle2 = m_tablescene->addEllipse(circle2Rect, circlePen, circleBrush);
        if (m_blockCircle2)
        {
            m_blockCircle2->setZValue(3.7);
            m_blockCircle2->setVisible(true); // 确保可见
            ShowLog(QString("[drawBlockCircles] 圆2已创建，Z值=%1，可见=%2")
                    .arg(m_blockCircle2->zValue())
                    .arg(m_blockCircle2->isVisible() ? "true" : "false"), log_color_blue);
        }
        else
        {
            ShowLog("[drawBlockCircles] 错误：无法创建第二个屏蔽圆", log_color_red);
            // 清理已创建的第一个圆
            if (m_blockCircle1)
            {
                m_tablescene->removeItem(m_blockCircle1);
                delete m_blockCircle1;
                m_blockCircle1 = nullptr;
            }
            return;
        }
        
        // 构建障碍物圆路径（用于点击判定）
        m_blockCirclesPath = QPainterPath();
        m_blockCirclesPath.addEllipse(m_blockCircleCenter1.x() - m_blockCircleRadius,
                                      m_blockCircleCenter1.y() - m_blockCircleRadius,
                                      2 * m_blockCircleRadius,
                                      2 * m_blockCircleRadius);
        m_blockCirclesPath.addEllipse(m_blockCircleCenter2.x() - m_blockCircleRadius,
                                      m_blockCircleCenter2.y() - m_blockCircleRadius,
                                      2 * m_blockCircleRadius,
                                      2 * m_blockCircleRadius);

        // 检查并扩展场景范围以包含所有圆
        QRectF currentSceneRect = m_tablescene->sceneRect();
        QRectF circlesBounds = circle1Rect.united(circle2Rect);
        
        // 如果圆的边界超出当前场景范围，扩展场景范围
        if (!currentSceneRect.contains(circlesBounds))
        {
            QRectF newSceneRect = currentSceneRect.united(circlesBounds);
            // 添加边距以确保圆完全可见
            newSceneRect.adjust(-50, -50, 50, 50);
            m_tablescene->setSceneRect(newSceneRect);
            
            ShowLog(QString("[drawBlockCircles] 场景范围已扩展以包含圆: x=%1, y=%2, w=%3, h=%4")
                    .arg(newSceneRect.x()).arg(newSceneRect.y())
                    .arg(newSceneRect.width()).arg(newSceneRect.height()), log_color_blue);
        }

        ShowLog(QString("[drawBlockCircles] 障碍物圆绘制完成：圆心1(%1, %2)，圆心2(%3, %4)，半径%5")
                .arg(m_blockCircleCenter1.x()).arg(m_blockCircleCenter1.y())
                .arg(m_blockCircleCenter2.x()).arg(m_blockCircleCenter2.y())
                .arg(m_blockCircleRadius), log_color_blue);
    }
    catch (...)
    {
        ShowLog("[drawBlockCircles] 异常：绘制屏蔽圆时发生异常", log_color_red);
        // 清理可能已创建的对象
        if (m_blockCircle1)
        {
            m_tablescene->removeItem(m_blockCircle1);
            delete m_blockCircle1;
            m_blockCircle1 = nullptr;
        }
        if (m_blockCircle2)
        {
            m_tablescene->removeItem(m_blockCircle2);
            delete m_blockCircle2;
            m_blockCircle2 = nullptr;
        }
        m_blockCirclesPath = QPainterPath();
    }
}


void MainWindow::clearBlockCircles()
{
    if (m_blockCircle1)
    {
        m_tablescene->removeItem(m_blockCircle1);
        delete m_blockCircle1;
        m_blockCircle1 = nullptr;
    }

    if (m_blockCircle2)
    {
        m_tablescene->removeItem(m_blockCircle2);
        delete m_blockCircle2;
        m_blockCircle2 = nullptr;
    }

    m_blockCirclesPath = QPainterPath();
    m_hasBlockCircles = false;

    ShowLog("障碍物圆已清除", log_color_blue);
}


int MainWindow::SetCameraParam()
{
    if (m_camerar == nullptr)
    {
        ShowLog("SetCameraParam:" + tr("相机为空"), log_color_red);
        return AC_ERR;
    }
    // 保存当前焦点控件
    QWidget *previousFocus = QApplication::focusWidget();

    // 设置标志 - 现在在自定义弹窗中
    m_inCustomDialog = true;
    // 隐藏全局键盘
    if (m_numberKeyboardDialog && m_numberKeyboardDialog->isVisible())
    {
        m_numberKeyboardDialog->hide();
    }
    // 参数设置弹窗
    QDialog dialog(this);
    dialog.setWindowTitle("相机参数设置");
    dialog.setWindowFlags(Qt::Dialog | Qt::Tool);
    dialog.show();
    QGridLayout grid(&dialog);

    // 创建局部键盘 - 父对象设置为对话框
    AeaQt::NumberKeyboardDialog *localKeyboard = new AeaQt::NumberKeyboardDialog(&dialog);
    localKeyboard->setWindowFlags(localKeyboard->windowFlags() | Qt::WindowTitleHint);

    // 创建弹窗管理器
    DialogEditorManager editorManager(&dialog, localKeyboard);

    QLabel *title = new QLabel("相机参数设置");
    grid.addWidget(title, 0, 0, 1, 3);

    int settingCount = m_paramConfigs.count();
    int nRet;
    int ret;

    // 加载用户集 将枚举值 "UserSetSelector" 设置为 1
    nRet = m_camerar->m_camera->SetEnumValue("UserSetSelector", 1);
    if (MV_OK != nRet)
    {

        printf("error: SetEnumValue UserSetSelector fail [%x]\n", nRet);
    }

    nRet = m_camerar->m_camera->SetEnumValue("UserSetDefault", 1);
    if (MV_OK != nRet)
    {

        printf("error: SetEnumValue UserSetDefault fail [%x]\n", nRet);
    }

    ret = m_camerar->m_camera->CommandExecute("UserSetLoad"); // 加载参数
    for (int i = 0; i < settingCount; ++i)
    {
        const CameraParamConfig &config = m_paramConfigs[i];

        QLabel *label = new QLabel(config.name + ":");
        grid.addWidget(label, i + 1, 0);

        QPushButton *btn = new QPushButton(&dialog);
        m_ConfigBtn[i] = btn;
        btn->setText("设置");
        btn->setFixedSize(70, 40);
        grid.addWidget(btn, i + 1, 2);
        connect(btn, &QPushButton::clicked, this, &MainWindow::SetValueBtn_clicked);

        // 根据参数类型选择不同的输入框类型
        switch (config.type)
        {
        case CameraParamConfig::Float:
        {
            QDoubleSpinBox *valueSpin = new QDoubleSpinBox(&dialog);
            valueSpin->setButtonSymbols(QAbstractSpinBox::NoButtons);
            valueSpin->setFixedSize(70, 40);
            valueSpin->setMinimum(config.minValue);
            valueSpin->setMaximum(config.maxValue);

            // 从相机获取当前参数值
            float currentValue;
            m_camerar->GetCameraParamFlt((Camerar::param_key)i, currentValue);
            valueSpin->setValue(currentValue);

            grid.addWidget(valueSpin, i + 1, 1);
            m_ConfigSpin[i] = valueSpin;
            break;
        }
        case CameraParamConfig::Int:
        {
            QSpinBox *intSpin = new QSpinBox(&dialog);
            intSpin->setReadOnly(true);
            intSpin->setButtonSymbols(QAbstractSpinBox::NoButtons);
            intSpin->setFixedSize(70, 40);
            intSpin->setMinimum(config.minValue);
            intSpin->setMaximum(config.maxValue);

            // 从相机获取当前参数值
            int currentValue;
            m_camerar->GetCameraParamInt((Camerar::param_key)i, currentValue);
            qDebug() << currentValue;
            intSpin->setValue(currentValue);

            grid.addWidget(intSpin, i + 1, 1);
            m_IntSpin[i] = intSpin;
            break;
        }
        case CameraParamConfig::Bool:
        {
            QCheckBox *checkBox = new QCheckBox(&dialog);

            // 从相机获取当前布尔参数值
            bool currentValue;
            m_camerar->GetCameraParamBool((Camerar::param_key)i, currentValue);
            checkBox->setChecked(currentValue);

            grid.addWidget(checkBox, i + 1, 1);
            m_BoolSpin[i] = checkBox;

            break;
        }
        case CameraParamConfig::Enum:
        {
            QComboBox *comboBox = new QComboBox(&dialog);

            // 枚举项从 m_paramConfigs 中读取
            if (config.name == "触发模式")
            {
                comboBox->addItem("关闭", 0);
                comboBox->addItem("打开", 1);
            }
            else if (config.name == "触发源")
            {
                comboBox->addItem("线路0", 0);
                comboBox->addItem("线路2", 2);
                comboBox->addItem("计数器0", 4);
                comboBox->addItem("软触发", 7);
                comboBox->addItem("多路", 25);
            }

            // 从相机获取当前枚举值
            int currentValue;
            m_camerar->GetCameraParamEnum((Camerar::param_key)i, currentValue);
            comboBox->setCurrentIndex(comboBox->findData(currentValue));

            grid.addWidget(comboBox, i + 1, 1);
            m_EnumSpin[i] = comboBox;
            break;
        }
        default:
            break;
        }
    }

    // 添加确定和取消按钮
    QDialogButtonBox *buttonBox = new QDialogButtonBox(&dialog);
    QPushButton *okButton = buttonBox->addButton(QDialogButtonBox::Ok);
    QPushButton *cancelButton = buttonBox->addButton(QDialogButtonBox::Cancel);
    okButton->setText(tr("确定"));
    cancelButton->setText(tr("取消"));
    grid.addWidget(buttonBox, settingCount + 1, 0, 1, 3);

    // 连接按钮信号
    connect(buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    // 使用标志来跟踪是否是通过按钮关闭的
    bool *closedByButton = new bool(false);

    // 跟踪按钮点击
    connect(okButton, &QPushButton::clicked, [closedByButton]() {
        *closedByButton = true;
    });
    connect(cancelButton, &QPushButton::clicked, [closedByButton]() {
        *closedByButton = true;
    });

    // 使用事件过滤器，让点击 X 号时也保存参数（调用 accept）
    class CloseEventFilter : public QObject {
    public:
        CloseEventFilter(QDialog *dialog, bool *buttonFlag, QObject *parent = nullptr)
            : QObject(parent), m_dialog(dialog), m_buttonFlag(buttonFlag) {}
    protected:
        bool eventFilter(QObject *obj, QEvent *event) override {
            if (obj == m_dialog && event->type() == QEvent::Close) {
                // 如果不是通过按钮关闭的（即点击 X 号），则改为 accept 以保存参数
                if (!*m_buttonFlag) {
                    m_dialog->accept();
                    return true; // 事件已处理
                }
            }
            return QObject::eventFilter(obj, event);
        }
    private:
        QDialog *m_dialog;
        bool *m_buttonFlag;
    };
    CloseEventFilter *closeFilter = new CloseEventFilter(&dialog, closedByButton, &dialog);
    dialog.installEventFilter(closeFilter);

    // 设置编辑器管理器
    editorManager.setupEditors();

    // 连接对话框关闭信号
    connect(&dialog, &QDialog::finished, this, [this, &dialog, localKeyboard, &editorManager, previousFocus, closedByButton](int result)
            {
                // 清理标志
                m_inCustomDialog = false;

                // 清理 closedByButton 指针
                delete closedByButton;

                // 清理管理器资源
                editorManager.cleanup();

                // 确保键盘隐藏
                if (localKeyboard->isVisible()) {
                    localKeyboard->hide();
                }

                // 删除键盘
                localKeyboard->deleteLater();

                // 恢复焦点到之前的控件
                if (previousFocus) {
                    QTimer::singleShot(100, [previousFocus]()
                                       {
                                           previousFocus->setFocus();
                                       });
                }

                // 恢复全局键盘的活跃状态
                if (m_numberKeyboardDialog) {
                    m_numberKeyboardDialog->setActive(true);
                    // 强制重新显示键盘
                    QTimer::singleShot(150, [this]()
                                       {
                                           if (m_numberKeyboardDialog && !m_numberKeyboardDialog->isVisible()) {
                                               QWidget *focusWidget = QApplication::focusWidget();
                                               if (focusWidget && m_numberKeyboardDialog->isInputWidget(focusWidget)) {
                                                   m_numberKeyboardDialog->setTargetWidget(focusWidget);
                                                   m_numberKeyboardDialog->show();
                                               }
                                           }
                                       });
                }

                // 如果用户通过关闭按钮退出，保存参数
                if (result == QDialog::Accepted)
                {
                    // 保存参数
                    int nRet = m_camerar->m_camera->CommandExecute("UserSetSave");

                    if (MV_OK != nRet)
                    {
                        printf("error: SetCommandValue fail [%x]\n", nRet);
                        ShowLog(tr("保存相机参数失败"), log_color_red);
                    }
                    else
                    {
                        ShowLog(tr("设置相机参数成功"));
                    }
                }
                else
                {
                    // 用户取消了操作，不保存参数
                    ShowLog(tr("取消设置相机参数"));
                }
            });

    // 显示对话框
    dialog.move(700,200);
    dialog.exec();

    // 清理指针
    for (int i = 0; i < settingCount; ++i)
    {
        m_ConfigSpin[i] = nullptr;
        m_IntSpin[i] = nullptr;
        m_BoolSpin[i] = nullptr;
        m_EnumSpin[i] = nullptr;
        m_ConfigBtn[i] = nullptr;
    }

    return AC_OK;
}
MainWindow::~MainWindow()
{
    // 停止并删除通信线程
    if (m_commThread != nullptr)
    {
        m_commThread->stopThread();
        m_commThread->wait(3000); // 等待线程结束
        delete m_commThread;
        m_commThread = nullptr;
    }

    // m_angleCalculationWatcher 和 m_yoloPreprocessWatcher 已删除，不再需要清理

    // 删除视觉计算模块
    if (m_visualCaculate != nullptr)
    {
        delete m_visualCaculate;
        m_visualCaculate = nullptr;
    }

    DestructYOLO();

    delete ui;
    if (m_communicator != nullptr)
    {
        delete m_communicator;
        m_communicator = nullptr;
    }
}

void MainWindow::SetValueBtn_clicked()
{
    QPushButton *btn = (QPushButton *)sender();
    int ret = AC_OK;
    int i;

    // 遍历所有参数设置的按钮
    for (i = 0; i < m_paramConfigs.count(); ++i)
    {
        // 判断是否为点击的按钮
        if (btn == m_ConfigBtn[i])
        {
            const CameraParamConfig &config = m_paramConfigs[i]; // 获取当前参数的配置
            int value_int = 0;
            float value_flt = 0.0f;
            bool value_bool = false;
            int value_enum = 0;

            switch (config.type)
            {
            case CameraParamConfig::Float:
            {
                if (m_ConfigSpin[i] == nullptr)
                {
                    ShowLog("SetValueBtn_clicked " + tr("空指针设置失败") + QString("%1").arg(i), log_color_red);
                    return;
                }

                m_Config[i] = m_ConfigSpin[i]->value(); // 获取输入框的值
                value_flt = m_Config[i];                // 转换为浮动类型

                ret = m_camerar->SetCameraParamFlt((Camerar::param_key)i, value_flt); // 调用相机接口设置值

                if (ret == AC_OK)
                {
                    ShowLog(tr("已设置") + config.name + QString("为: %1").arg(m_Config[i]));
                }
                else
                {
                    ShowLog(tr("参数设置失败"), log_color_red);
                }
                break;
            }
            case CameraParamConfig::Int:
            {
                if (m_IntSpin[i] == nullptr)
                {
                    ShowLog("SetValueBtn_clicked " + tr("空指针设置失败") + QString("%1").arg(i), log_color_red);
                    return;
                }

                m_Config[i] = m_IntSpin[i]->value(); // 获取输入框的值
                value_int = m_Config[i];             // 转换为整数类型

                ret = m_camerar->SetCameraParamInt((Camerar::param_key)i, value_int); // 调用相机接口设置值

                if (ret == AC_OK)
                {
                    ShowLog(tr("已设置") + config.name + QString("为: %1").arg(m_Config[i]));
                }
                else
                {
                    ShowLog(tr("参数设置失败"), log_color_red);
                }
                break;
            }
            case CameraParamConfig::Enum:
            {
                if (m_EnumSpin[i] == nullptr)
                {
                    ShowLog("SetValueBtn_clicked " + tr("空指针设置失败") + QString("%1").arg(i), log_color_red);
                    return;
                }

                // 获取选中的枚举值
                value_enum = m_EnumSpin[i]->currentData().toInt(); // 获取对应的枚举值

                ret = m_camerar->SetCameraParamEnum((Camerar::param_key)i, value_enum); // 调用相机接口设置值

                if (ret == AC_OK)
                {
                    ShowLog(tr("已设置") + config.name + QString("为: %1").arg(value_enum));
                }
                else
                {
                    ShowLog(tr("参数设置失败"), log_color_red);
                }

                // 设置完成之后再进行判断
                m_camerar->GetCameraParamEnum(Camerar::TriggerMode, m_camerar->BMode);
                if (m_camerar->BMode)
                {
                    // ui->BtnCollectImg->setText("开始抓图");
                    emit ShowLog("注册触发回调函数");
                    qDebug() << "注册触发回调函数";
                    qDebug() << m_camerar->BMode;
                }
                else
                {
                    m_camerar->m_camera->StopGrabbing();
                    // ui->BtnCollectImg->setText("采集图像");
                    emit ShowLog("注销触发回调函数");
                    qDebug() << "注销触发回调函数";
                    qDebug() << m_camerar->BMode;
                }

                break;
            }

            case CameraParamConfig::Bool:
            {
                if (m_BoolSpin[i] == nullptr)
                {
                    ShowLog("SetValueBtn_clicked " + tr("空指针设置失败") + QString("%1").arg(i), log_color_red);
                    return;
                }

                // 获取布尔值（选中为 true，未选中为 false）
                value_bool = m_BoolSpin[i]->isChecked();

                ret = m_camerar->SetCameraParamBool((Camerar::param_key)i, value_bool); // 调用相机接口设置值

                if (ret == AC_OK)
                {
                    ShowLog(tr("已设置") + config.name + QString("为: %1").arg(value_bool ? "True" : "False"));
                }
                else
                {
                    ShowLog(tr("参数设置失败"), log_color_red);
                }
                break;
            }

            default:
            {
                ShowLog(tr("未知参数类型"), log_color_red);
                break;
            }
            break;
            }
        }
    }
}
void MainWindow::ShowLog(QString msg, Log_color color)
{
    QDateTime date;
    date.setDate(QDate::currentDate());
    date.setTime(QTime::currentTime());
    QString log = date.toString("yyyy:MM:dd hh:mm:ss : ") + msg;

    if (color == log_color_red)
    {
        ui->BrowserLog->append("<font color=red face=Microsoft YaHei size=5>" + log + "</font>" + "<font color=black></font>");
    }
    else if (color == log_color_blue)
    {
        ui->BrowserLog->append("<font color=blue face=Microsoft YaHei size=5>" + log + "</font>" + "<font color=black></font>");
    }
    else if (color == log_color_green)
    {
        ui->BrowserLog->append("<font color=darkGreen face=Microsoft YaHei size=5>" + log + "</font>" + "<font color=black></font>");
    }
    else
    {
        ui->BrowserLog->append("<font color=black face=Microsoft YaHei size=5>" + log + "</font>");
    }
}

void MainWindow::DeleteShowLog()
{
    ui->BrowserLog->clear();
}

void MainWindow::ShowLogList(QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> Msg)
{
    int i = 0;
    for (Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU msg : Msg)
    {
        ShowLog(tr("第 %1 组 数据 : Communicator :: %2 、 Number : %3").arg(i++).arg(msg.idx).arg(msg.value), log_color_green);
    }
    ShowLog("数据发送完毕", log_color_blue);
}

void MainWindow::BtnPathend_Clicked()
{
    onContextDrawRequested();
    // 兼容一下结束按钮
    if (!m_currentPathPoints.isEmpty())
    {
        m_allPaths.push_back(m_currentPathPoints);
        m_currentPathPoints.clear();
    }
    // 打印全部历史路径的点迹坐标
    qDebug() << "All path points (mm):";
    for (int i = 0; i < m_allPaths.size(); ++i)
    {
        const auto &path = m_allPaths[i];
        qDebug() << "Path" << i << "(" << path.size() << "pts ):";
        for (const auto &pt : path)
        {
            qDebug() << "(" << QString::number(pt.x(), 'f', 2) << "," << QString::number(pt.y(), 'f', 2) << ")";
        }
    }
    m_hasLastPoint = false;
    ShowLog("This trajectory planning has ended.", log_color_blue);
}

void MainWindow::Rect_Limit(double Long, double Width)
{
    if (!m_tablescene)
    {
        return;
    }

    const double length = std::abs(Long);
    const double height = std::abs(Width);
    if (length < 1e-6 || height < 1e-6)
    {
        ShowLog("矩形限制长度或宽度无效，无法设置安全区域", log_color_red);
        return;
    }

    // 删除旧的矩形限制
    if (m_rectLimit)
    {
        m_tablescene->removeItem(m_rectLimit);
        delete m_rectLimit;
        m_rectLimit = nullptr;
    }

    // 长宽各分一半，以原点为中心（X 轴对称，Y 轴保持在工作区上半部分）
    m_rectLimitHalfWidth = length / 2.0;
    m_rectLimitHalfHeight = height / 2.0;
    m_hasRectLimit = true;

    m_rectLimitBounds = QRectF(-m_rectLimitHalfWidth,
                               0.0,
                               length,
                               height);

    // 绘制矩形限制
    QPainterPath rectPath;
    rectPath.addRect(m_rectLimitBounds);

    QPen rectPen(QColor(200, 100, 100)); // 使用不同颜色区分矩形限制
    rectPen.setStyle(Qt::DashLine);
    rectPen.setWidthF(2.0);

    m_rectLimit = m_tablescene->addPath(rectPath, rectPen);
    m_rectLimit->setZValue(5); // 设置层级，确保可见

    ShowLog(QString("矩形限制已设置: 长=%1 mm, 宽=%2 mm").arg(length).arg(height), log_color_blue);
}

void MainWindow::InitRobot()
{
    double L1 = ui->L1Value->value(); // mm 325
    double L2 = ui->L2Value->value(); // mm 275
    const double deg2rad = M_PI / 180.0;
    double predictedAngle = m_predictedAngleDeg;
    double predictedAltitude = m_predictedAltitude;
    double J1 = ui->J1Angle->value() - predictedAngle; // 限位角度（度）
    double J2 = ui->J2Angle->value() - predictedAngle;

    // 若限位角度太小（如 0），则默认使用 ±180°
    double J1Eff = (std::abs(J1) > 0.1) ? J1 : 180.0;
    double J2Eff = (std::abs(J2) > 0.1) ? J2 : 180.0;

    double t1_min = -J1Eff * deg2rad;
    double t1_max = J1Eff * deg2rad;
    double t2_min = -J2Eff * deg2rad;
    double t2_max = J2Eff * deg2rad;
    robot = new ScaraRobotEnhanced(L1, L2, Orientation::Y_PLUS,
                                   t1_min, t1_max, t2_min, t2_max,
                                   0.0349,   // 2度容差
                                   M_PI / 2, // 90度最大角度变化
                                   this);    // 设置父对象

    // 连接 ShowLog 信号到 MainWindow 的 ShowLog 槽
    if (robot)
    {
        connect(robot, &ScaraRobotEnhanced::ShowLog, this, &MainWindow::ShowLog);
    }
}

void MainWindow::PoseToJoints_Clicked()
{
    // 获取机器人参数
    DeleteShowLog(); /// --- 清空对话框
    double L1 = ui->L1Value->value(); // mm 325
    double L2 = ui->L2Value->value(); // mm 275
    const double deg2rad = M_PI / 180.0;
    double predictedAngle = m_predictedAngleDeg;
    double predictedAltitude = m_predictedAltitude;
    double J1 = ui->J1Angle->value() - predictedAngle; // 限位角度（度）
    double J2 = ui->J2Angle->value() - predictedAngle;

    // 若限位角度太小（如 0），则默认使用 ±180°
    double J1Eff = (std::abs(J1) > 0.1) ? J1 : 180.0;
    double J2Eff = (std::abs(J2) > 0.1) ? J2 : 180.0;

    double t1_min = -J1Eff * deg2rad;
    double t1_max = J1Eff * deg2rad;
    double t2_min = -J2Eff * deg2rad;
    double t2_max = J2Eff * deg2rad;

    robot->SetAngel(t1_min, t1_max, t2_min, t2_max, 0.0349, M_PI / 2);

    ShowLog(QString("Predicted altitude: %1 mm, angle offset: %2°")
                .arg(predictedAltitude, 0, 'f', 3)
                .arg(predictedAngle, 0, 'f', 3),
            log_color_blue);

    // 若仍有未提交的当前路径，则自动提交
    if (!m_currentPathPoints.isEmpty())
    {
        m_allPaths.push_back(m_currentPathPoints);
        m_currentPathPoints.clear();
        m_hasLastPoint = false;
    }

    if (m_allPaths.isEmpty())
    {
        qDebug() << "No paths available. Click BtnPathend after drawing to finalize a path.";
        ShowLog("没有可用路径，请先绘制路径", log_color_red);
        return;
    }

    // 仅处理最新绘制的路径，避免复用旧数据
    const int latestIndex = m_allPaths.size() - 1;
    std::vector<JointState> allTrajectoryPoints;
    std::vector<QPointF> allWorldPoints;

    const auto &path2d = m_allPaths[latestIndex];
    if (path2d.size() < 2)
    {
        qDebug() << "Latest path skipped: need at least 2 points.";
        ShowLog("最新路径点数不足，无法规划", log_color_red);
        return;
    }

    // 转换为 Point2D 并投影到可达工作空间
    std::vector<Point2D> waypoints;
    waypoints.reserve(path2d.size());

    const double sumL = L1 + L2;
    const double diffL = std::abs(L1 - L2);

    for (int k = 0; k < path2d.size(); ++k)
    {
        const auto &pt = path2d[k];
        double x = pt.x();
        double y = pt.y();
        double r = std::hypot(x, y);

        if (r > sumL + 1e-6 || r < diffL - 1e-6)
        {
            double targetR = std::clamp(r, diffL, sumL);
            double scale = (r > 1e-9) ? (targetR / r) : 0.0;
            double nx = x * scale;
            double ny = y * scale;
            qDebug() << "  Waypoint" << k << "projected from ("
                     << QString::number(x, 'f', 2) << ","
                     << QString::number(y, 'f', 2) << ") to ("
                     << QString::number(nx, 'f', 2) << ","
                     << QString::number(ny, 'f', 2) << ")";
            waypoints.emplace_back(nx, ny);
        }
        else
        {
            waypoints.emplace_back(x, y);
        }
    }

    if (m_hasRectLimit && !areWaypointsWithinCurrentLimit(waypoints))
    {
        ShowLog("路径点超出当前安全限制，请调整矩形限制或重新绘制路径", log_color_red);
        return;
    }

    // 样条插值 + 几何深度
    // // base=8, max_depth=5
    std::optional<std::vector<JointState>> traj;
    if (m_modeCheck == 1)
    {
        traj = robot->worldToJointBatch(waypoints);
        ShowLog(tr("逆运动解析"), log_color_green);
    }
    else if (m_modeCheck == 0)
    {
        // 使用更大的参数以提高成功率：base_points_per_segment=8, max_subdivision_depth=5
        // 之前使用 1, 2 太小，容易导致规划失败
        traj = robot->planTrajectory(waypoints, 1, 2, true);
        ShowLog(tr("逆运动解析--- 插值"), log_color_green);
    }
    if (!traj) // 查看各起始点 -- 中间点 -- 结束点之间的IK可行性
    {
        qDebug() << "Latest path: trajectory planning failed.";

        // 调试：逐点检查 IK 可行性
        for (size_t k = 0; k < waypoints.size(); ++k)
        {
            auto js = robot->inverseKinematics(waypoints[k].x, waypoints[k].y);
            qDebug() << "  Waypoint" << static_cast<int>(k)
                     << (js ? "OK" : "FAIL")
                     << " at (" << QString::number(waypoints[k].x, 'f', 2)
                     << "," << QString::number(waypoints[k].y, 'f', 2) << ")";
            if (js)
            {
                qDebug() << "    θ1:" << QString::number(js->theta1 * 180.0 / M_PI, 'f', 2)
                         << "°, θ2:" << QString::number(js->theta2 * 180.0 / M_PI, 'f', 2) << "°";
            }
        }
        ShowLog("轨迹规划失败，请检查路径点", log_color_red);
        return;
    }

    qDebug() << "Latest path: Joint trajectory (theta1, theta2) with"
             << static_cast<int>(traj->size()) << "points:";

    // 显示轨迹信息并保存对应的世界坐标
    std::vector<QPointF> trajectoryWorldPoints;
    trajectoryWorldPoints.reserve(traj->size());
    for (size_t j = 0; j < traj->size(); ++j)
    {
        const auto &js = (*traj)[j];
        double deg1 = js.theta1 * 180.0 / M_PI;
        double deg2 = js.theta2 * 180.0 / M_PI;

        auto positions = robot->forwardKinematics(js.theta1, js.theta2);
        const auto &end_effector = positions[1];
        trajectoryWorldPoints.emplace_back(end_effector.x, end_effector.y);

        qDebug() << "("
                 << QString::number(js.theta1, 'f', 6) << ","
                 << QString::number(js.theta2, 'f', 6) << ") = ("
                 << QString::number(deg1, 'f', 2) << "°, "
                 << QString::number(deg2, 'f', 2) << "°)";
    }

    // 去除重复点（可能由于规划细分产生重叠点）
    const double duplicateTolerance = 0.5; // mm
    std::vector<JointState> dedupTrajectory;
    std::vector<QPointF> dedupWorldPoints;
    dedupTrajectory.reserve(traj->size());
    dedupWorldPoints.reserve(traj->size());

    QPointF lastPoint;
    bool hasLast = false;
    for (size_t j = 0; j < traj->size(); ++j)
    {
        const QPointF &point = trajectoryWorldPoints[j];
        bool isDuplicate = false;
        if (hasLast)
        {
            QLineF seg(lastPoint, point);
            isDuplicate = seg.length() <= duplicateTolerance;
        }

        if (!hasLast || !isDuplicate)
        {
            dedupTrajectory.push_back((*traj)[j]);
            dedupWorldPoints.push_back(point);
            lastPoint = point;
            hasLast = true;
        }
    }

    if (dedupTrajectory.size() != traj->size())
    {
        qDebug() << "Trajectory deduplicated: from"
                 << traj->size() << "to" << dedupTrajectory.size() << "points.";
        ShowLog(QString("轨迹去重：由 %1 点减少到 %2 点").arg(traj->size()).arg(dedupTrajectory.size()),
                log_color_blue);
    }

    const std::vector<JointState> &finalTrajectory =
        dedupTrajectory.empty() ? *traj : dedupTrajectory;
    const std::vector<QPointF> &finalWorldPoints =
        dedupWorldPoints.empty() ? trajectoryWorldPoints : dedupWorldPoints;

    // 轨迹统计信息
    if (finalTrajectory.size() >= 2)
    {
        double max_delta1 = 0.0, max_delta2 = 0.0;
        for (size_t j = 1; j < finalTrajectory.size(); ++j)
        {
            const auto &prev = finalTrajectory[j - 1];
            const auto &curr = finalTrajectory[j];
            double delta1 = std::abs(robot->normalizeAngle(curr.theta1 - prev.theta1));
            double delta2 = std::abs(robot->normalizeAngle(curr.theta2 - prev.theta2));
            max_delta1 = std::max(max_delta1, delta1);
            max_delta2 = std::max(max_delta2, delta2);
        }
        qDebug() << "  Max angle changes: Δθ1 =" << QString::number(max_delta1 * 180.0 / M_PI, 'f', 2)
                 << "°, Δθ2 =" << QString::number(max_delta2 * 180.0 / M_PI, 'f', 2) << "°";
    }

    // 收集当前路径的轨迹点
    if (!finalTrajectory.empty())
    {
        allTrajectoryPoints.insert(allTrajectoryPoints.end(),
                                   finalTrajectory.begin(),
                                   finalTrajectory.end());
        allWorldPoints.insert(allWorldPoints.end(),
                              finalWorldPoints.begin(),
                              finalWorldPoints.end());
    }

    // 绘制规划的轨迹（绿色，置于顶层）
    if (!finalTrajectory.empty() && m_tablescene)
    {
        // 清除之前的规划轨迹
        auto removeLineItem = [](QGraphicsLineItem *line)
        {
            if (!line)
                return;
            if (line->scene())
            {
                line->scene()->removeItem(line);
            }
            delete line;
        };
        for (QGraphicsLineItem *line : m_plannedTrajectoryLines)
        {
            removeLineItem(line);
        }
        m_plannedTrajectoryLines.clear();

        auto removeEllipseItem = [](QGraphicsEllipseItem *item)
        {
            if (!item)
                return;
            if (item->scene())
            {
                item->scene()->removeItem(item);
            }
            delete item;
        };
        for (QGraphicsEllipseItem *point : m_plannedTrajectoryPoints)
        {
            removeEllipseItem(point);
        }
        m_plannedTrajectoryPoints.clear();

        // 绘制新的规划轨迹
        QPen greenPen(Qt::green);
        greenPen.setWidthF(3.5);
        QBrush greenBrush(Qt::green);

        const qreal pointRadius = 2.5;
        const qreal highZValue = 100; // 第二层级：规划轨迹（低于关节动画200，高于其他元素）

        // 绘制轨迹点和连线
        QPointF prevPoint;
        bool hasPrevPoint = false;

        for (size_t j = 0; j < finalTrajectory.size(); ++j)
        {
            QPointF currentPoint;
            if (j < finalWorldPoints.size())
            {
                currentPoint = finalWorldPoints[j];
            }

            // 绘制点
            QGraphicsEllipseItem *pointItem = m_tablescene->addEllipse(
                currentPoint.x() - pointRadius,
                currentPoint.y() - pointRadius,
                2 * pointRadius,
                2 * pointRadius,
                greenPen,
                greenBrush);
            if (pointItem)
            {
                pointItem->setZValue(highZValue);
                m_plannedTrajectoryPoints.append(pointItem);
            }

            // 绘制连线
            if (hasPrevPoint)
            {
                QGraphicsLineItem *lineItem = m_tablescene->addLine(
                    QLineF(prevPoint, currentPoint),
                    greenPen);
                if (lineItem)
                {
                    lineItem->setZValue(highZValue - 1); // 略低于点，但仍在顶层
                    m_plannedTrajectoryLines.append(lineItem);
                }
            }

            prevPoint = currentPoint;
            hasPrevPoint = true;
        }

        ShowLog(QString("已绘制 %1 个规划轨迹点（绿色）").arg(finalTrajectory.size()), log_color_green);
    }

    // 发送所有轨迹数据到主机（一次性发送）
    if (!allTrajectoryPoints.empty() && m_communicator != nullptr)
    {
        if (allTrajectoryPoints.size() != allWorldPoints.size())
        {
            ShowLog("轨迹点与世界坐标数量不匹配，取消发送", log_color_red);
        }
        else
        {
            sendTrajectoryToHost(allTrajectoryPoints, allWorldPoints);
            ShowLog(QString("已发送 %1 个轨迹点到主机").arg(allTrajectoryPoints.size()), log_color_green);
        }
    }
    else if (allTrajectoryPoints.empty())
    {
        ShowLog("没有有效的轨迹数据可发送", log_color_red);
    }
}

void MainWindow::PointClear_Clicked()
{
    // 记录当前是否存在矩形限制及其尺寸，用于清空后恢复
    const bool hadRectLimit = m_hasRectLimit;
    const double rectWidth = m_rectLimitBounds.width();
    const double rectHeight = m_rectLimitBounds.height();

    // 清空实时轨迹
    // clearRealtimeTrajectory(false);

    // 清空数据容器与状态
    m_currentPathPoints.clear();
    m_allPaths.clear();
    m_hasLastPoint = false;
    m_lastScenePoint = QPointF();

    // 在清空场景之前，先清理关节动画指针（避免访问已删除的对象）
    // 注意：不需要手动删除，因为clear()会删除所有项
    m_joint1Line = nullptr;
    m_joint2Line = nullptr;
    m_baseJoint = nullptr;
    m_middleJoint = nullptr;
    m_endEffector = nullptr;
    m_endEffectorCoordText = nullptr;
    m_endEffectorXLine = nullptr;
    m_endEffectorYLine = nullptr;

    // 在清空场景之前，先清理屏蔽圆指针（避免访问已删除的对象）
    m_blockCircle1 = nullptr;
    m_blockCircle2 = nullptr;
    m_blockCirclesPath = QPainterPath();

    // 清空场景（会删除所有QGraphicsItem）
    if (m_tablescene)
    {
        m_tablescene->clear();
    }

    // 失效旧指针，避免悬空引用
    m_outerArc = nullptr;
    m_innerArc = nullptr;
    m_angleForbiddenArc = nullptr;
    m_outerCircleFrame = nullptr;
    m_maxLimitArc = nullptr;
    m_leftLimitArc = nullptr;
    m_rightLimitArc = nullptr;
    m_postureForbiddenArc = nullptr;
    m_postureForbiddenPath = QPainterPath();
    m_rectAngleForbiddenArc = nullptr;
    m_rectAngleForbiddenPath = QPainterPath();
    m_rectBottomRedForbiddenArc = nullptr;
    m_rectBottomRedForbiddenPath = QPainterPath();
    m_rectBetweenArcsBlueArc = nullptr;
    m_rectBetweenArcsBluePath = QPainterPath();
    m_rectLeftArc = nullptr;
    m_rectRightArc = nullptr;
    m_coordTextItem = nullptr;
    // 场景清空后，旧的矩形指针已失效，这里仅置空指针，保留逻辑标志与尺寸
    m_rectLimit = nullptr;
    m_plannedTrajectoryLines.clear();
    m_plannedTrajectoryPoints.clear();
    // 清空硬触发轨迹（场景clear()已删除图形项，只需清空指针列表）
    m_hardTriggerTrajectoryLines.clear();
    m_hardTriggerTrajectoryPoints.clear();

    // 重新构建静态场景元素：边界、坐标轴、网格、坐标浮标、工作空间外框
    m_tablescene->setSceneRect(kAxisXMin, kAxisYMin, kAxisXMax - kAxisXMin, kAxisYMax - kAxisYMin);
    drawAxes();

    // 背景网格
    Draw_Grid(); // 绘制网格背景
    // 浮动坐标标签
    m_coordTextItem = m_tablescene->addText("");
    m_coordTextItem->setDefaultTextColor(QColor(40, 40, 40));
    m_coordTextItem->setZValue(10);

    // 恢复工作空间半圆与外框（与初始化保持一致）
    double L1 = ui ? ui->L1Value->value() : 325.0;
    double L2 = ui ? ui->L2Value->value() : 275.0;
    // 清空后快速重绘工作区，使用较低采样避免卡顿
    drawWorkspaceArcs(L1, L2, false);
    
    // 如果存在屏蔽圆配置，重新绘制屏蔽圆
    if (m_hasBlockCircles && m_blockCircleRadius > 0.0)
    {
        drawBlockCircles();
    }

    // 如果之前设置过矩形限制，则在清空后重新绘制该矩形限制
    if (hadRectLimit && rectWidth > 1e-6 && rectHeight > 1e-6)
    {
        Rect_Limit(rectWidth, rectHeight);
    }

    // 清空实时轨迹缓存
    m_hasLastRealtimePoint = false;
    m_lastRealtimePoint = QPointF();
    m_realtimePointItems.clear();
    m_realtimeTrajectoryLines.clear();

    // 注意：关节动画指针已在clear()之前设置为nullptr，不需要再次清理

    // 重置发送相关状态
    m_pendingTrajectory.clear();
    m_pendingWorldPoints.clear();
    m_totalTrajectoryPoints = 0;
    PackNum = 0;
    Send_flag = false;
    m_isResending = false; // 重置重传标志

    statusBar()->clearMessage();
}

void MainWindow::ClearPos_Clicked()
{
    clearRealtimeTrajectory(true);
    ShowLog("已清空轨迹与数据。", log_color_blue);
}

void MainWindow::BtnModeCheck_Clicked()
{
    int value = ui->ModeCheck->currentIndex();
    m_modeCheck = value;
    // 保存到配置文件
    if (m_config != nullptr)
    {
        m_config->setValue("WorkMode/Index", value);
        m_config->sync(); // 立即同步到文件
        ShowLog(QString("工作模式已保存: %1").arg(value), log_color_green);
    }
    else
    {
        ShowLog("配置文件未初始化，无法保存工作模式", log_color_red);
    }

    // 发送到主机
    if (m_communicator != nullptr)
    {
        if (m_communicator->WriteCom(Communicator::Work_Mode, static_cast<quint16>(value)) == AC_OK)
        {
            ShowLog(QString("工作模式已发送到主机: %1").arg(value), log_color_blue);
        }
        else
        {
            ShowLog("发送工作模式到主机失败", log_color_red);
        }
    }
    else
    {
        ShowLog("通信器未初始化，无法发送工作模式", log_color_red);
    }
}

void MainWindow::Jrke_Clicked() // 安全检测
{
    // 保存当前焦点控件
    QWidget *previousFocus = QApplication::focusWidget();

    // 设置标志 - 现在在自定义弹窗中
    m_inCustomDialog = true;

    // 隐藏全局键盘
    if (m_numberKeyboardDialog && m_numberKeyboardDialog->isVisible())
    {
        m_numberKeyboardDialog->hide();
    }

    // 创建对话框
    QDialog dialog(this);
    dialog.setWindowTitle("添加安全限制！！");
    dialog.setWindowFlags(Qt::Dialog | Qt::WindowTitleHint | Qt::Tool);
    dialog.show(); // 显式调用 show() 可能仍然需要，根据你的环境

    QFormLayout form(&dialog);
    form.setContentsMargins(20, 20, 20, 20);
    form.setSpacing(20);
    // 创建局部键盘 - 父对象设置为对话框
    AeaQt::NumberKeyboardDialog *localKeyboard = new AeaQt::NumberKeyboardDialog(&dialog);
    localKeyboard->setWindowFlags(localKeyboard->windowFlags() | Qt::WindowTitleHint);

    // 创建弹窗管理器
    DialogEditorManager editorManager(&dialog, localKeyboard);

    // 封装输入框创建函数
    auto createLineEdit = [&](const QString &defaultValue) -> QLineEdit *
    {
        QLineEdit *edit = new QLineEdit(&dialog);
        edit->setValidator(new QDoubleValidator(-10000, 10000, 3, &dialog));
        edit->setText(defaultValue);
        edit->setObjectName(QString("Edit_%1").arg(defaultValue)); // 设置对象名以便调试
        edit->setMinimumSize(120, 30);                             // 宽度和高度都增加一倍
        return edit;
    };

    // 输入框：圆心X
    QLineEdit *centerXEdit = createLineEdit("0.0");
    form.addRow("长:", centerXEdit);

    // 输入框：圆心Y
    QLineEdit *centerYEdit = createLineEdit("0.0");
    form.addRow("宽:", centerYEdit);
    // 添加按钮
    QDialogButtonBox buttonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, Qt::Horizontal, &dialog);
    form.addRow(&buttonBox);
    QObject::connect(&buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(&buttonBox, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    // 设置编辑器管理器
    editorManager.setupEditors();

    // 连接对话框关闭信号
    connect(&dialog, &QDialog::finished, this, [this, &dialog, localKeyboard, &editorManager, previousFocus]()
            {
                // 清理标志
                m_inCustomDialog = false;

                // 清理管理器资源
                editorManager.cleanup();

                // 确保键盘隐藏
                if (localKeyboard->isVisible()) {
                    localKeyboard->hide();
                }

                // 删除键盘
                localKeyboard->deleteLater();

                // 恢复焦点到之前的控件
                if (previousFocus) {
                    QTimer::singleShot(100, [previousFocus]()
                                       {
                                           previousFocus->setFocus();
                                       });
                }

                // 恢复全局键盘的活跃状态
                if (m_numberKeyboardDialog) {
                    m_numberKeyboardDialog->setActive(true);
                    // 强制重新显示键盘
                    QTimer::singleShot(150, [this]()
                                       {
                                           if (m_numberKeyboardDialog && !m_numberKeyboardDialog->isVisible()) {
                                               QWidget *focusWidget = QApplication::focusWidget();
                                               if (focusWidget && m_numberKeyboardDialog->isInputWidget(focusWidget)) {
                                                   m_numberKeyboardDialog->setTargetWidget(focusWidget);
                                                   m_numberKeyboardDialog->show();
                                               }
                                           }
                                       });
                } });

    // 显示对话框
    if (dialog.exec() == QDialog::Accepted)
    {
        QPointF center(centerXEdit->text().toDouble(), centerYEdit->text().toDouble());
        Rect_Limit(center.rx(), center.ry());
        ShowLog(tr("长: %1 , 宽 : %2").arg(center.rx()).arg(center.ry()), log_color_blue);
    }
}

void MainWindow::DeleteJrke_Clicked()
{
    if (!m_rectLimit && !m_hasRectLimit)
    {
        ShowLog("当前没有可删除的矩形限制", log_color_blue);
        return;
    }

    if (m_rectLimit)
    {
        m_tablescene->removeItem(m_rectLimit);
        delete m_rectLimit;
        m_rectLimit = nullptr;
    }

    m_hasRectLimit = false;
    m_rectLimitHalfWidth = 0.0;
    m_rectLimitHalfHeight = 0.0;
    m_rectLimitBounds = QRectF();

    ShowLog("已删除矩形限制，恢复默认半圆安全范围", log_color_blue);
}

void MainWindow::Reduce_Clicked()
{
    if (ui->PointgraphicsView == nullptr || ui->Scale == nullptr)
    {
        return;
    }

    auto applyZoom = [&](bool zoomIn)
    {
        QTransform transform = ui->PointgraphicsView->transform();
        double currentScale = std::abs(transform.m11());
        double step = ui->Scale ? ui->Scale->value() / 100.0 : 1.1;
        if (step < 1e-3)
            step = 1.1;
        double factor = zoomIn ? step : 1.0 / step;
        const double minScale = 0.1;
        const double maxScale = 10.0;
        double targetScale = currentScale * factor;
        if (targetScale < minScale)
        {
            factor = minScale / currentScale;
            targetScale = minScale;
        }
        else if (targetScale > maxScale)
        {
            factor = maxScale / currentScale;
            targetScale = maxScale;
        }
        ui->PointgraphicsView->scale(factor, factor);
        ShowLog(QString("缩小视图，当前缩放: %1%").arg(targetScale * 100, 0, 'f', 1), log_color_blue);
    };

    applyZoom(false);
}

void MainWindow::GetPos_Clicked()
{
    if (!m_tablescene)
    {
        ShowLog("轨迹画布未初始化，无法记录点位", log_color_red);
        return;
    }

    // 依赖关节动画/实时轨迹的最新末端点
    if (!m_hasLastRealtimePoint)
    {
        ShowLog("暂无关节动画点位可用，请先运行机械臂", log_color_red);
        return;
    }

    // 使用末端执行器的最新世界坐标作为示教点
    QPointF scenePos = m_lastRealtimePoint;
    scenePos.setX(std::clamp(scenePos.x(), kAxisXMin, kAxisXMax));
    scenePos.setY(std::clamp(scenePos.y(), kAxisYMin, kAxisYMax));

    // 安全范围检测（半圆/矩形）
    if (!isPointInWorkspaceLimit(scenePos))
    {
        ShowLog("示教点超出当前工作空间限制，未记录", log_color_red);
        return;
    }

    // 若尚未进入直线规划，自动进入手动示教模式
    if (!m_linePlanningActive)
    {
        m_linePlanningActive = true;
        if (ui && ui->PointgraphicsView)
        {
            ui->PointgraphicsView->setLinePlanningActive(true);
        }
        if (m_currentPathPoints.isEmpty())
        {
            m_hasLastPoint = false;
            m_lastScenePoint = QPointF();
        }
        ShowLog("已自动开启直线规划（手动示教），可继续记录点位", log_color_blue);
    }

    // 去重：与上一条示教点距离过近则忽略
    if (!m_currentPathPoints.isEmpty())
    {
        QLineF seg(m_currentPathPoints.last(), scenePos);
        if (seg.length() < 0.5) // 0.5mm 内视为同一点
        {
            ShowLog("示教点与上一点距离过近，已忽略", log_color_blue);
            return;
        }
    }

    // 绘制示教点与连线
    const qreal dotR = 3.0;
    QPen pen(Qt::darkBlue);
    pen.setWidthF(1.5);
    QBrush brush(Qt::blue);
    m_tablescene->addEllipse(scenePos.x() - dotR, scenePos.y() - dotR,
                             2 * dotR, 2 * dotR, pen, brush);

    if (m_hasLastPoint)
    {
        QPen linePen(Qt::red);
        linePen.setWidthF(1.5);
        m_tablescene->addLine(QLineF(m_lastScenePoint, scenePos), linePen);
    }

    m_lastScenePoint = scenePos;
    m_hasLastPoint = true;
    m_currentPathPoints.push_back(scenePos);

    ShowLog(QString("已记录示教点: X=%1 mm, Y=%2 mm")
                .arg(scenePos.x(), 0, 'f', 2)
                .arg(scenePos.y(), 0, 'f', 2),
            log_color_green);
}

void MainWindow::RecordLastWorldCoord()
{
    // 依赖实时轨迹/关节动画的最新末端点
    if (!m_hasLastRealtimePoint)
    {
        ShowLog("暂无世界坐标可记录，请先运行机械臂", log_color_red);
        return;
    }

    m_lastWorldCoord = m_lastRealtimePoint;
    m_hasLastWorldCoord = true;

    ShowLog(QString("已记录最后世界坐标: X=%1 mm, Y=%2 mm")
                .arg(m_lastWorldCoord.x(), 0, 'f', 2)
                .arg(m_lastWorldCoord.y(), 0, 'f', 2),
            log_color_green);
}

void MainWindow::OpenPath_Clicked()
{
    // 先清空点位
    ClearPos_Clicked();
    // 打开文件对话框选择 JSON 文件
    QString fileName = QFileDialog::getOpenFileName(
        this,
        tr("打开路径文件"),
        "",
        tr("JSON Files (*.json);;All Files (*)"));

    if (fileName.isEmpty())
    {
        return;
    }

    // 读取 JSON 文件
    QFile file(fileName);
    if (!file.open(QIODevice::ReadOnly))
    {
        // QMessageBox::warning(this, tr("错误"), tr("无法打开文件: %1").arg(fileName));
        ShowLog(QString("无法打开文件: %1").arg(fileName), log_color_red);
        return;
    }

    QByteArray data = file.readAll();
    file.close();

    // 解析 JSON
    QJsonParseError error;
    QJsonDocument doc = QJsonDocument::fromJson(data, &error);
    if (error.error != QJsonParseError::NoError)
    {
        // QMessageBox::warning(this, tr("错误"), tr("JSON 解析错误: %1").arg(error.errorString()));
        ShowLog(QString("JSON 解析错误: %1").arg(error.errorString()), log_color_red);
        return;
    }

    QJsonObject rootObj = doc.object();

    // 检查版本（可选）
    QString version = rootObj.value("version").toString("1.0");

    // 读取路径点数据
    QJsonArray pathPointsArray = rootObj.value("path_points").toArray();
    if (pathPointsArray.isEmpty())
    {
        // QMessageBox::warning(this, tr("警告"), tr("文件中没有路径点数据"));

        ShowLog("文件中没有路径点数据", log_color_red);
        return;
    }

    // 清空当前路径点
    m_currentPathPoints.clear();

    // 加载路径点
    for (const QJsonValue &value : pathPointsArray)
    {
        QJsonObject pointObj = value.toObject();
        double x = pointObj.value("x").toDouble();
        double y = pointObj.value("y").toDouble();
        m_currentPathPoints.append(QPointF(x, y));
    }

    // 显示加载的路径点
    ShowLog(QString("成功加载 %1 个路径点").arg(m_currentPathPoints.size()), log_color_green);

    // 在场景中绘制加载的路径点（可视化）
    if (!m_currentPathPoints.isEmpty() && m_tablescene)
    {
        const qreal dotR = 3.0; // 点半径
        QPen pen(Qt::blue);
        pen.setWidthF(1.5);
        QBrush brush(Qt::blue);

        QPointF lastPoint;
        bool hasLastPoint = false;

        for (const QPointF &point : m_currentPathPoints)
        {
            // 绘制点
            m_tablescene->addEllipse(point.x() - dotR, point.y() - dotR,
                                     2 * dotR, 2 * dotR, pen, brush);

            // 与前一个点连线
            if (hasLastPoint)
            {
                QPen linePen(Qt::red);
                linePen.setWidthF(1.5);
                m_tablescene->addLine(QLineF(lastPoint, point), linePen);
            }

            lastPoint = point;
            hasLastPoint = true;
        }

        // 更新状态
        if (!m_currentPathPoints.isEmpty())
        {
            m_lastScenePoint = m_currentPathPoints.last();
            m_hasLastPoint = true;
        }
    }
    ShowLog(tr("成功 , 成功加载 %1 个路径点").arg(m_currentPathPoints.size()), log_color_green);
}

void MainWindow::SavePath_Clicked()
{
    // 检查是否有路径数据可保存
    // 优先保存 m_currentPathPoints，如果为空则保存 m_allPaths 中最后一条路径
    QVector<QPointF> pathToSave;

    if (!m_currentPathPoints.isEmpty())
    {
        pathToSave = m_currentPathPoints;
    }
    else if (!m_allPaths.isEmpty())
    {
        // 如果当前路径为空，保存最后一条已完成的路径
        pathToSave = m_allPaths.last();
    }
    else
    {
        // QMessageBox::warning(this, tr("警告"), tr("没有路径数据可保存"));
        ShowLog("没有路径数据可保存", log_color_red);
        return;
    }

    if (pathToSave.isEmpty())
    {
        // QMessageBox::warning(this, tr("警告"), tr("路径数据为空"));
        ShowLog("路径数据为空", log_color_red);
        return;
    }

    // 打开文件保存对话框
    QString fileName = QFileDialog::getSaveFileName(
        this,
        tr("保存路径文件"),
        "",
        tr("JSON Files (*.json);;All Files (*)"));

    if (fileName.isEmpty())
    {
        return;
    }

    // 确保文件扩展名为 .json
    if (!fileName.endsWith(".json", Qt::CaseInsensitive))
    {
        fileName += ".json";
    }

    // 构建 JSON 对象
    QJsonObject rootObj;
    rootObj.insert("version", "1.0");
    rootObj.insert("point_count", static_cast<int>(pathToSave.size()));

    // 构建路径点数组
    QJsonArray pathPointsArray;
    for (const QPointF &point : pathToSave)
    {
        QJsonObject pointObj;
        pointObj.insert("x", point.x());
        pointObj.insert("y", point.y());
        pathPointsArray.append(pointObj);
    }
    rootObj.insert("path_points", pathPointsArray);

    // 创建 JSON 文档
    QJsonDocument doc(rootObj);

    // 保存到文件
    QFile file(fileName);
    if (!file.open(QIODevice::WriteOnly))
    {
        // QMessageBox::warning(this, tr("错误"), tr("无法保存文件: %1").arg(fileName));
        ShowLog(QString("无法保存文件: %1").arg(fileName), log_color_red);
        return;
    }

    file.write(doc.toJson(QJsonDocument::Indented));
    file.close();

    ShowLog(QString("成功保存 %1 个路径点到文件: %2").arg(pathToSave.size()).arg(fileName), log_color_green);
}

void MainWindow::Enlarge_Clicked()
{
    if (ui->PointgraphicsView == nullptr || ui->Scale == nullptr)
    {
        return;
    }

    auto applyZoom = [&](bool zoomIn)
    {
        QTransform transform = ui->PointgraphicsView->transform();
        double currentScale = std::abs(transform.m11());
        double step = ui->Scale ? ui->Scale->value() / 100.0 : 1.1;
        if (step < 1e-3)
            step = 1.1;
        double factor = zoomIn ? step : 1.0 / step;
        const double minScale = 0.1;
        const double maxScale = 10.0;
        double targetScale = currentScale * factor;
        if (targetScale < minScale)
        {
            factor = minScale / currentScale;
            targetScale = minScale;
        }
        else if (targetScale > maxScale)
        {
            factor = maxScale / currentScale;
            targetScale = maxScale;
        }
        ui->PointgraphicsView->scale(factor, factor);
        ShowLog(QString("放大视图，当前缩放: %1%").arg(targetScale * 100, 0, 'f', 1), log_color_blue);
    };

    applyZoom(true);
}

void MainWindow::BtnLineDraw_Clicked()
{
    // 启动直线规划模式
    if (m_linePlanningActive)
    {
        ShowLog(tr("直线规划已激活，请先结束当前规划"), log_color_blue);
        return;
    }

    // 清空之前的轨迹数据
    m_currentPathPoints.clear();
    m_hasLastPoint = false;
    m_lastScenePoint = QPointF();

    // 激活直线规划状态
    m_linePlanningActive = true;
    if (ui && ui->PointgraphicsView)
    {
        ui->PointgraphicsView->setLinePlanningActive(true);
    }
    ShowLog(tr("直线规划已启动，请在PointgraphicsView中点击进行多点轨迹规划"), log_color_green);
}

void MainWindow::onContextDrawRequested()
{
    // 结束直线规划模式
    if (!m_linePlanningActive)
    {
        ShowLog(tr("直线规划未激活"), log_color_blue);
        return;
    }

    // 如果有未提交的当前路径，自动提交
    if (!m_currentPathPoints.isEmpty())
    {
        m_allPaths.push_back(m_currentPathPoints);
        m_currentPathPoints.clear();
        m_hasLastPoint = false;
        ShowLog(tr("已保存当前路径点"), log_color_green);
    }

    // 将直线规划状态改为空闲
    m_linePlanningActive = false;
    if (ui && ui->PointgraphicsView)
    {
        ui->PointgraphicsView->setLinePlanningActive(false);
    }
    ShowLog(tr("直线规划已结束，状态已重置为空闲"), log_color_green);
}

void MainWindow::onContextDeleteRequested()
{
    clearRealtimeTrajectory(true);
    ShowLog(tr("已清除实时轨迹，保留最后一个点"), log_color_blue);
}

void MainWindow::drawRealtimeTrajectoryPoint(double x, double y)
{
    if (!m_tablescene)
    {
        return;
    }

    // 仅在工作空间限制内绘制（矩形或半圆）
    QPointF pt(x, y);
    if (!isPointInWorkspaceLimit(pt))
    {
        return;
    }

    // QPointF pt(x, y);

    // 简单降采样：如果移动距离太小，则不绘制，避免线过密和资源浪费
    if (m_hasLastRealtimePoint)
    {
        QLineF seg(m_lastRealtimePoint, pt);
        if (seg.length() < 1.0) // 小于 1mm 不画
        {
            return;
        }
    }

    constexpr int kRecentLineCount = 30;
    constexpr int kMaxRealtimeLines = 1500;
    const QColor recentColor(Qt::blue);
    const QColor historyColor(Qt::red);

    // 如果存在上一个点，绘制连线
    if (m_hasLastRealtimePoint)
    {
        QPen linePen(recentColor);
        linePen.setWidthF(2.0);
        QGraphicsLineItem *lineItem = m_tablescene->addLine(
            QLineF(m_lastRealtimePoint, pt),
            linePen);
        if (lineItem)
        {
            lineItem->setZValue(5);
            m_realtimeTrajectoryLines.append(lineItem);

            // 如果线段过多，清理最旧的，避免内存占用过大导致卡顿
            while (m_realtimeTrajectoryLines.size() > kMaxRealtimeLines)
            {
                QGraphicsLineItem *oldLine = m_realtimeTrajectoryLines.front();
                if (oldLine)
                {
                    if (oldLine->scene())
                    {
                        oldLine->scene()->removeItem(oldLine);
                    }
                    delete oldLine;
                }
                m_realtimeTrajectoryLines.remove(0);
            }

            // 更新历史线的颜色（最近30条为蓝色，其余为红色）
            const int totalLines = m_realtimeTrajectoryLines.size();
            for (int i = 0; i < totalLines; ++i)
            {
                QGraphicsLineItem *line = m_realtimeTrajectoryLines[i];
                bool isRecent = (i >= std::max(0, totalLines - kRecentLineCount));
                QPen pen(isRecent ? recentColor : historyColor);
                pen.setWidthF(2.0);
                line->setPen(pen);
            }
        }
    }

    m_lastRealtimePoint = pt;
    m_hasLastRealtimePoint = true;
}

void MainWindow::clearRealtimeTrajectory(bool keepLastPoint)
{
    auto removeLineItem = [&](QGraphicsLineItem *item)
    {
        if (!item)
            return;
        if (item->scene())
        {
            item->scene()->removeItem(item);
        }
        delete item;
    };

    if (keepLastPoint && !m_realtimeTrajectoryLines.isEmpty())
    {
        // 保留最后一条线
        QGraphicsLineItem *lastLine = m_realtimeTrajectoryLines.last();
        for (int i = 0; i < m_realtimeTrajectoryLines.size() - 1; ++i)
        {
            removeLineItem(m_realtimeTrajectoryLines[i]);
        }
        m_realtimeTrajectoryLines.clear();
        if (lastLine)
        {
            m_realtimeTrajectoryLines.append(lastLine);
            m_hasLastRealtimePoint = true;
            m_lastRealtimePoint = lastLine->line().p2();
        }
        else
        {
            m_hasLastRealtimePoint = false;
            m_lastRealtimePoint = QPointF();
        }
    }
    else
    {
        for (QGraphicsLineItem *line : m_realtimeTrajectoryLines)
        {
            removeLineItem(line);
        }
        m_realtimeTrajectoryLines.clear();
        m_hasLastRealtimePoint = false;
        m_lastRealtimePoint = QPointF();
    }

    // 清理旧的点迹（兼容代码）
    auto removePointItem = [&](QGraphicsEllipseItem *item)
    {
        if (!item)
            return;
        if (item->scene())
        {
            item->scene()->removeItem(item);
        }
        delete item;
    };
    for (QGraphicsEllipseItem *item : m_realtimePointItems)
    {
        removePointItem(item);
    }
    m_realtimePointItems.clear();
}

void MainWindow::getUIValues(double &L1, double &L2, double &J1Limit, double &J2Limit)
{
    if (ui != nullptr)
    {
        L1 = ui->L1Value->value();
        L2 = ui->L2Value->value();
        J1Limit = ui->J1Angle->value();
        J2Limit = ui->J2Angle->value();
    }
    else
    {
        L1 = 325.0;
        L2 = 275.0;
        J1Limit = 128.0;
        J2Limit = 145.0;
    }
}

void MainWindow::sendTrajectoryToHost(const std::vector<JointState> &trajectory,
                                      const std::vector<QPointF> &worldPoints,
                                      const std::vector<float> &j4Angles)
{
    if (trajectory.empty() || m_communicator == nullptr)
    {
        return;
    }
    if (trajectory.size() != worldPoints.size())
    {
        ShowLog("轨迹点数量与世界坐标数量不一致，无法发送", log_color_red);
        return;
    }

    const size_t pointCount = trajectory.size();
    
    // 检查关节4角度数组，如果为空或大小不匹配，则使用默认值0
    bool useJ4Angles = (!j4Angles.empty() && j4Angles.size() == pointCount);
    if (!useJ4Angles && !j4Angles.empty())
    {
        ShowLog(QString("警告：关节4角度数组大小(%1)与轨迹点数(%2)不匹配，将使用默认值0")
                .arg(j4Angles.size()).arg(pointCount), log_color_green);
    }

    // 1. 先发送 Send_Num（总点数）
    quint32 numValue = static_cast<quint32>(pointCount);
    quint16 numL = static_cast<quint16>(numValue & 0xFFFF);
    QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> numData;
    Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU numReg;
    numReg.idx = Communicator::Send_Num;
    numReg.value = numL;
    numData.append(numReg);
    ShowLogList(numData);
    if (m_communicator->WriteCom(numData) != AC_OK)
    {
        ShowLog("发送轨迹点数失败", log_color_red);
        return;
    }

    // 2. 立即发送第一组关节数据（第一个点）
    logJointPacketDegrees(trajectory[0]);
    int value = ui->Z_height->value();
    double j4Angle = useJ4Angles ? static_cast<double>(j4Angles[0]) : 0.0;

    QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> firstPointData =
        TrajectorySender::buildJointWorldPacket(
            trajectory[0],
            worldPoints[0],
            value,
            j4Angle);
    ShowLogList(firstPointData);
    ShowLog(tr("J4 one : %1").arg(j4Angle),log_color_green);
    if (m_communicator->WriteCom(firstPointData) != AC_OK)
    {
        ShowLog("发送第一组关节数据失败", log_color_red);
        return;
    }

    // 3. 发送 Send_Num 标志位（111表示还有后续数据，222表示最后一个点）
    quint16 flagValue = (pointCount == 1) ? 222 : 111; // 如果只有一个点，发送222；否则发送111
    if (m_communicator->WriteCom(Communicator::Send_Num, flagValue) != AC_OK)
    {
        ShowLog("发送 Send_Num 标志位失败", log_color_red);
        return;
    }

    // 保存轨迹数据到线程
    if (m_commThread != nullptr)
    {
        // 传递完整的轨迹数据，包括 worldPoints 和 j4Angles（如果可用）
        if (useJ4Angles)
        {
            m_commThread->setPendingTrajectory(trajectory, pointCount, worldPoints, j4Angles);
        }
        else
        {
            // 如果没有 j4Angles，传递空向量以保持兼容性
            m_commThread->setPendingTrajectory(trajectory, pointCount, worldPoints, std::vector<float>());
        }
        m_commThread->setPackNum(1); // 第一个点已发送，下一个从索引1开始  /// --- 从第一点开始
        
        // 设置轨迹数据到轨迹发送器
        if (m_trajectorySender != nullptr)
        {
            m_trajectorySender->setTrajectoryData(trajectory, worldPoints, pointCount);
            m_trajectorySender->setZHeight(ui->Z_height->value());
            if (useJ4Angles)
            {
                m_trajectorySender->setJ4Angles(j4Angles);
            }
            else
            {
                m_trajectorySender->clearJ4Angles();  // 清除角度数组，使用默认值0
            }
        }
        m_commThread->setSendFlag(true);
        m_commThread->setSendFlagAgain(true); // 允许重发
    }

    // 同时保存到MainWindow（用于兼容）
    m_pendingTrajectory = trajectory;
    m_pendingWorldPoints = worldPoints;
    m_totalTrajectoryPoints = pointCount;
    PackNum = 1;
    Send_flag = true;
    Send_flagAgain = true;
        
        // 设置轨迹数据到轨迹发送器
        if (m_trajectorySender != nullptr)
        {
            m_trajectorySender->setTrajectoryData(trajectory, worldPoints, pointCount);
            m_trajectorySender->setZHeight(ui->Z_height->value());
            if (useJ4Angles)
            {
                m_trajectorySender->setJ4Angles(j4Angles);
            }
            else
            {
                m_trajectorySender->clearJ4Angles();  // 清除角度数组，使用默认值0
            }
        }

    qDebug() << "成功发送第一个轨迹点，等待主机确认后继续发送";
    ShowLog(QString("已发送第一个轨迹点，共 %1 个点待发送").arg(pointCount), log_color_green);
}

void MainWindow::logJointPacketDegrees(const JointState &js)
{
    const double radToDeg = 180.0 / M_PI;
    double deg1 = js.theta1 * radToDeg;
    double deg2 = js.theta2 * radToDeg;
    ShowLog(tr("J1: %1°, J2: %2°").arg(deg1, 0, 'f', 3).arg(deg2, 0, 'f', 3), log_color_blue);
}

int MainWindow::InitCommunicator()
{
    if (m_communicator != nullptr)
    {
        ShowLog("InitCommunicator:" + tr("已经存在"));
        return AC_OK;
    }

    m_communicator = new Communicator;
    if (m_communicator == nullptr)
    {
        return AC_ERR;
    }

    connect(m_communicator, &Communicator::ShowLog, this, &MainWindow::ShowLog);
    return AC_OK;
}

bool MainWindow::eventFilter(QObject *watched, QEvent *event)
{
    // 全局软键盘：当输入控件已经持有焦点时，单击它并不会触发 focusChanged。
    // 这里额外监听鼠标事件，对所有支持的输入控件主动拉起软键盘，
    // 以保证“点击即可输入”的一致体验。
    if ((event->type() == QEvent::MouseButtonPress ||
         event->type() == QEvent::MouseButtonDblClick) &&
        !m_inCustomDialog)
    {
        QMouseEvent *mouseEvent = static_cast<QMouseEvent *>(event);
        if (mouseEvent && mouseEvent->button() == Qt::LeftButton)
        {
            QWidget *widget = qobject_cast<QWidget *>(watched);
            QWidget *inputTarget = resolveInputWidget(widget);
            if (inputTarget)
            {
                // 检查控件是否被屏蔽键盘
                if (isKeyboardBlocked(inputTarget))
                {
                    return QMainWindow::eventFilter(watched, event);
                }

                bool supportedType =
                    qobject_cast<QLineEdit *>(inputTarget) ||
                    qobject_cast<QSpinBox *>(inputTarget) ||
                    qobject_cast<QDoubleSpinBox *>(inputTarget);

                if (supportedType)
                {
                    if (!inputTarget->hasFocus())
                    {
                        inputTarget->setFocus(Qt::MouseFocusReason);
                    }

                    if (!m_numberKeyboardDialog->isVisible() ||
                        m_lastKeyboardTarget != inputTarget)
                    {
                        ShowKeyboard(inputTarget);
                    }
                }
            }
        }
    }

    // 仅处理 PointgraphicsView 的点击（仅在直线规划激活状态下）
    if (watched == ui->PointgraphicsView->viewport())
    {
        if (event->type() == QEvent::MouseButtonPress)
        {
            QMouseEvent *mouseEvent = static_cast<QMouseEvent *>(event);
            if (mouseEvent->button() == Qt::LeftButton)
            {
                // 只有在直线规划激活状态下才允许绘制
                if (!m_linePlanningActive)
                {
                    return QMainWindow::eventFilter(watched, event);
                }

                QPointF scenePos = ui->PointgraphicsView->mapToScene(mouseEvent->pos());
                // 将坐标限制在范围内
                scenePos.setX(std::clamp(scenePos.x(), kAxisXMin, kAxisXMax));
                scenePos.setY(std::clamp(scenePos.y(), kAxisYMin, kAxisYMax));
                
                ShowLog(QString("[点击事件] 点击坐标: (%.2f, %.2f)").arg(scenePos.x()).arg(scenePos.y()), log_color_blue);
                
                // 检查点是否在工作空间限制内（矩形或半圆）
                if (!isPointInWorkspaceLimit(scenePos))
                {
                    ShowLog("[点击事件] 点击点超出工作空间限制，忽略", log_color_green);
                    return true; // 忽略范围外点击
                }

                // 如果是第一次点击，计算最优姿态解并更新工作区间
                ShowLog(QString("[第一次点击检测] m_currentPathPoints.isEmpty()=%1, robot=%2")
                        .arg(m_currentPathPoints.isEmpty() ? "true" : "false")
                        .arg(robot ? "非空" : "nullptr"),
                        log_color_blue);
                
                if (m_currentPathPoints.isEmpty())
                {
                    ShowLog("[第一次点击检测] 检测到第一次点击（路径点为空）", log_color_green);
                    
                    if (!robot)
                    {
                        ShowLog("[第一次点击检测] 警告：robot对象为nullptr，无法计算逆运动学解", log_color_green);
                    }
                    else
                    {
                        // 获取当前机器人位置 (ui->S_X, ui->S_Y)
                        double currentX = ui ? ui->S_X->value() : 0.0;
                        double currentY = ui ? ui->S_Y->value() : 0.0;
                        
                        // 计算当前机器人位置的关节角度（用于姿态解评估）
                        std::optional<JointState> currentState = std::nullopt;
                        if (std::abs(currentX) > 1e-6 || std::abs(currentY) > 1e-6)
                        {
                            currentState = robot->inverseKinematics(currentX, currentY, std::nullopt, false);
                        }
                        
                        // 计算点击点的两种姿态解（"<" 和 ">"）
                        // 通过强制不同的 theta2 符号来获取两种解
                        std::optional<JointState> solutionElbowDown;  // "<" 姿态（theta2 <= 0）
                        std::optional<JointState> solutionElbowUp;   // ">" 姿态（theta2 > 0）
                        
                        // 先尝试获取 "<" 姿态解（theta2 <= 0）
                        // 通过传入一个 theta2 < 0 的前状态来引导选择
                        JointState guideElbowDown(0.0, -0.1);  // 引导选择 "<" 姿态
                        auto ikElbowDown = robot->inverseKinematics(
                            scenePos.x(), scenePos.y(), guideElbowDown, false);
                        if (ikElbowDown.has_value() && ikElbowDown->theta2 <= 0.0)
                        {
                            solutionElbowDown = ikElbowDown;
                        }
                        
                        // 再尝试获取 ">" 姿态解（theta2 > 0）
                        JointState guideElbowUp(0.0, 0.1);  // 引导选择 ">" 姿态
                        auto ikElbowUp = robot->inverseKinematics(
                            scenePos.x(), scenePos.y(), guideElbowUp, false);
                        if (ikElbowUp.has_value() && ikElbowUp->theta2 > 0.0)
                        {
                            solutionElbowUp = ikElbowUp;
                        }
                        
                        // 如果引导方法失败，尝试多次调用 inverseKinematics 获取两种解
                        if (!solutionElbowDown.has_value() || !solutionElbowUp.has_value())
                        {
                            // 尝试不同的前状态来获取两种解
                            for (int attempt = 0; attempt < 10; ++attempt)
                            {
                                double guideTheta1 = (attempt * 0.3) * M_PI;
                                double guideTheta2 = attempt % 2 == 0 ? -0.5 : 0.5;
                                JointState guide(guideTheta1, guideTheta2);
                                
                                auto ik = robot->inverseKinematics(
                                    scenePos.x(), scenePos.y(), guide, false);
                                
                                if (ik.has_value())
                                {
                                    if (ik->theta2 <= 0.0 && !solutionElbowDown.has_value())
                                    {
                                        solutionElbowDown = ik;
                                    }
                                    else if (ik->theta2 > 0.0 && !solutionElbowUp.has_value())
                                    {
                                        solutionElbowUp = ik;
                                    }
                                    
                                    if (solutionElbowDown.has_value() && solutionElbowUp.has_value())
                                    {
                                        break;
                                    }
                                }
                            }
                        }
                        
                        // 评估最优姿态解：比较两种解的关节1角度变化
                        std::optional<JointState> bestSolution;
                        bool isElbowDown = false;
                        
                        if (currentState.has_value())
                        {
                            double currentTheta1 = currentState->theta1;
                            double minDelta = std::numeric_limits<double>::max();
                            
                            if (solutionElbowDown.has_value())
                            {
                                double delta1 = std::abs(ScaraRobotEnhanced::normalizeAngle(
                                    solutionElbowDown->theta1 - currentTheta1));
                                if (delta1 < minDelta)
                                {
                                    minDelta = delta1;
                                    bestSolution = solutionElbowDown;
                                    isElbowDown = true;
                                }
                            }
                            
                            if (solutionElbowUp.has_value())
                            {
                                double delta1 = std::abs(ScaraRobotEnhanced::normalizeAngle(
                                    solutionElbowUp->theta1 - currentTheta1));
                                if (delta1 < minDelta)
                                {
                                    minDelta = delta1;
                                    bestSolution = solutionElbowUp;
                                    isElbowDown = false;
                                }
                            }
                        }
                        else
                        {
                            // 如果没有当前状态，优先选择 "<" 姿态
                            if (solutionElbowDown.has_value())
                            {
                                bestSolution = solutionElbowDown;
                                isElbowDown = true;
                            }
                            else if (solutionElbowUp.has_value())
                            {
                                bestSolution = solutionElbowUp;
                                isElbowDown = false;
                            }
                        }
                        
                        if (bestSolution.has_value())
                        {
                            double theta1_current = bestSolution->theta1;
                            double theta2_current = bestSolution->theta2;
                            
                            // 判断姿态解类型，并仅打印一次姿态信息（1 或 2，1 代表 "<"，2 代表 ">"）
                            QString postureType = isElbowDown ? "1" : "2";
                            ShowLog(QString("姿态解：%1").arg(postureType), log_color_green);
                            
                            // 获取当前关节长度
                            double L1 = ui ? ui->L1Value->value() : 325.0;
                            double L2 = ui ? ui->L2Value->value() : 275.0;

                            // 第一次点击时，仅绘制左右两个极限圆弧（不刷新整个工作空间）
                            drawJointLimitArcsOnly(L1, L2, theta1_current, theta2_current);
                        }
                        else
                        {
                            ShowLog(QString("[逆运动学计算] 无法计算点击点(%.2f, %.2f)的逆运动学解，使用默认工作空间")
                                    .arg(scenePos.x()).arg(scenePos.y()),
                                    log_color_green);
                        }
                    }
                }
                else
                {
                    ShowLog(QString("[第一次点击检测] 不是第一次点击，当前路径点数量: %1").arg(m_currentPathPoints.size()),
                            log_color_blue);
                }

                // 绘制一个小圆点
                const qreal dotR = 3.0;
                QPen pen(Qt::darkBlue);
                pen.setWidthF(1.5);
                QBrush brush(Qt::blue);
                m_tablescene->addEllipse(scenePos.x() - dotR, scenePos.y() - dotR, 2 * dotR, 2 * dotR, pen, brush);

                // 与上一个点连线（同一路径中）
                if (m_hasLastPoint)
                {
                    QPen linePen(Qt::red);
                    linePen.setWidthF(1.5);
                    m_tablescene->addLine(QLineF(m_lastScenePoint, scenePos), linePen);
                }

                // 更新状态与容器
                m_lastScenePoint = scenePos;
                m_hasLastPoint = true;
                m_currentPathPoints.push_back(scenePos);

                // 截获事件，避免视图拖拽干扰点击
                return true;
            }
        }
    }
    if (m_inCustomDialog)
    {
        return QMainWindow::eventFilter(watched, event);
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::onSceneMouseMoved(double x, double y)
{
    // 仅在范围内显示坐标
    if (x >= kAxisXMin && x <= kAxisXMax && y >= kAxisYMin && y <= kAxisYMax)
    {
        QString text = QString("X: %1 mm  Y: %2 mm").arg(x, 0, 'f', 3).arg(y, 0, 'f', 3);
        statusBar()->showMessage(text);
        if (m_coordTextItem)
        {
            m_coordTextItem->setPlainText(text);
            // 将文本放在鼠标附近，并保持在可视范围
            QPointF pos(x + 10, y + 10);
            pos.setX(std::clamp(pos.x(), kAxisXMin, kAxisXMax - 150));
            pos.setY(std::clamp(pos.y(), kAxisYMin, kAxisYMax - 20));
            m_coordTextItem->setPos(pos);
            m_coordTextItem->setVisible(true);
        }
    }
    else
    {
        statusBar()->clearMessage();
        if (m_coordTextItem)
            m_coordTextItem->setVisible(false);
    }
}

void MainWindow::drawAxes()
{
    QPen axisPen(Qt::darkGray);
    axisPen.setWidthF(1.0);
    // X/Y 主轴（仅显示上半部：一、二象限）
    m_tablescene->addLine(QLineF(kAxisXMin, 0.0, kAxisXMax, 0.0), axisPen); // X 轴
    m_tablescene->addLine(QLineF(0.0, kAxisYMin, 0.0, kAxisYMax), axisPen); // Y 轴（从 0 到 Ymax）

    // 刻度与标签（每 100mm 主刻度，50mm 次刻度）
    const double major = 50.0;
    const double minor = 50.0;
    QPen tickPen(Qt::black);
    tickPen.setWidthF(0.8);
    QPen minorTickPen(QColor(120, 120, 120));
    minorTickPen.setWidthF(0.6);

    // X 轴刻度
    for (double x = std::ceil(kAxisXMin / minor) * minor; x <= kAxisXMax + 1e-6; x += minor)
    {
        bool isMajor = std::fmod(std::abs(x), major) < 1e-6 || std::abs(std::fmod(std::abs(x), major) - major) < 1e-6;
        double len = isMajor ? 10.0 : 5.0;
        m_tablescene->addLine(QLineF(x, -len, x, len), isMajor ? tickPen : minorTickPen);
        if (isMajor)
        {
            auto *txt = m_tablescene->addText(QString::number(x, 'f', 0));
            txt->setDefaultTextColor(Qt::black);
            txt->setPos(x + 2, 12);
            txt->setScale(0.8);
            // 数轴文字不随视图缩放/翻转，避免镜像
            txt->setFlag(QGraphicsItem::ItemIgnoresTransformations);
        }
    }

    // Y 轴刻度
    for (double y = std::ceil(kAxisYMin / minor) * minor; y <= kAxisYMax + 1e-6; y += minor)
    {
        bool isMajor = std::fmod(std::abs(y), major) < 1e-6 || std::abs(std::fmod(std::abs(y), major) - major) < 1e-6;
        double len = isMajor ? 10.0 : 5.0;
        m_tablescene->addLine(QLineF(-len, y, len, y), isMajor ? tickPen : minorTickPen);
        if (isMajor)
        {
            auto *txt = m_tablescene->addText(QString::number(y, 'f', 0));
            txt->setDefaultTextColor(Qt::black);
            txt->setPos(12, y + 2);
            txt->setScale(0.8);
            // 数轴文字不随视图缩放/翻转，避免镜像
            txt->setFlag(QGraphicsItem::ItemIgnoresTransformations);
        }
    }

    // 外边框
    QPen borderPen(QColor(180, 180, 180));
    borderPen.setStyle(Qt::DashLine);
    m_tablescene->addRect(QRectF(QPointF(kAxisXMin, kAxisYMin), QPointF(kAxisXMax, kAxisYMax)), borderPen);
}
// UI更新槽函数（从线程接收）
void MainWindow::onUpdateJointAngles(double deg1, double deg2, double height, double deg4)
{
    if (ui != nullptr)
    {
        ui->J1->setValue(deg1);
        ui->J2->setValue(deg2);
        ui->J3->setValue(height);
        ui->J4->setValue(deg4);
    }
}

void MainWindow::onUpdateWorldCoords(double worldX, double worldY)
{
    if (ui != nullptr)
    {
        ui->S_X->setValue(worldX);
        ui->S_Y->setValue(worldY);
    }
}


/**
 * @brief 同时更新关节角度和世界坐标，用于关节动画
 * @param deg1 J1角度（度）
 * @param deg2 J2角度（度）
 * @param worldX 世界坐标X（mm）
 * @param worldY 世界坐标Y（mm）
 */
void MainWindow::onUpdateJointAndWorld(double deg1, double deg2, double worldX, double worldY)
{
    // 更新UI显示
    if (ui != nullptr)
    {
        ui->J1->setValue(deg1);
        ui->J2->setValue(deg2);
        ui->S_X->setValue(worldX);
        ui->S_Y->setValue(worldY);
    }

    // 转换为弧度
    const double deg2rad = M_PI / 180.0;
    double theta1 = deg1 * deg2rad;
    double theta2 = deg2 * deg2rad;

    // 更新关节动画
    updateJointAnimation(theta1, theta2, worldX, worldY);

    // 绘制实时轨迹
    drawRealtimeTrajectoryPoint(worldX, worldY);
}

/**
 * @brief 更新并绘制SCARA机械臂关节动画
 * @param theta1 J1关节角度（弧度）
 * @param theta2 J2关节角度（弧度）
 * @param worldX 末端执行器世界坐标X（mm）
 * @param worldY 末端执行器世界坐标Y（mm）
 */
void MainWindow::updateJointAnimation(double theta1, double theta2, double worldX, double worldY)
{
    if (!m_tablescene)
    {
        return;
    }
    // 获取关节长度
    double L1 = ui ? ui->L1Value->value() : 325.0;
    double L2 = ui ? ui->L2Value->value() : 275.0;

    // 使用正运动学计算关节位置（与通信线程中的计算保持一致）
    // 创建机器人实例用于正运动学计算
    const double deg2rad = M_PI / 180.0;
    double J1Limit = ui ? ui->J1Angle->value() : 128.0;
    double J2Limit = ui ? ui->J2Angle->value() : 145.0;
    double J1Eff = (std::abs(J1Limit) > 0.1) ? J1Limit : 180.0;
    double J2Eff = (std::abs(J2Limit) > 0.1) ? J2Limit : 180.0;
    double t1_min = -J1Eff * deg2rad;
    double t1_max = J1Eff * deg2rad;
    double t2_min = -J2Eff * deg2rad;
    double t2_max = J2Eff * deg2rad;

    ScaraRobotEnhanced robot(L1, L2, Orientation::Y_PLUS,
                             t1_min, t1_max, t2_min, t2_max,
                             0.0349, M_PI / 2);

    // 使用正运动学计算关节位置
    auto positions = robot.forwardKinematics(theta1, theta2);
    const auto &joint1 = positions[0];      // 中间关节位置
    const auto &endEffector = positions[1]; // 末端执行器位置

    // 转换为QPointF（场景坐标）
    QPointF basePos(0.0, 0.0);
    QPointF joint1Pos(joint1.x, joint1.y);
    QPointF endEffectorPos(endEffector.x, endEffector.y);

    // 删除旧的关节绘制项
    auto removeItem = [&](QGraphicsItem *item)
    {
        if (!item)
            return;
        if (item->scene())
        {
            item->scene()->removeItem(item);
        }
        delete item;
    };

    removeItem(m_joint1Line);
    removeItem(m_joint2Line);
    removeItem(m_baseJoint);
    removeItem(m_middleJoint);
    removeItem(m_endEffector);
    removeItem(m_endEffectorCoordText);
    removeItem(m_endEffectorXLine);
    removeItem(m_endEffectorYLine);

    // ========== 绘制第一关节（L1）：圆棒 ==========
    const qreal rodRadius = 8.0; // 圆棒半径（mm）
    QLineF joint1Line(basePos, joint1Pos);
    double joint1Angle = std::atan2(joint1Line.dy(), joint1Line.dx()) * 180.0 / M_PI;
    double joint1Length = joint1Line.length();

    QPainterPath joint1Path;
    // 绘制圆角矩形（圆棒）
    QRectF rodRect(0, -rodRadius, joint1Length, 2 * rodRadius);
    joint1Path.addRoundedRect(rodRect, rodRadius, rodRadius);

    m_joint1Line = m_tablescene->addPath(joint1Path);
    if (m_joint1Line)
    {
        // 设置位置和旋转
        m_joint1Line->setPos(basePos);
        m_joint1Line->setRotation(joint1Angle);
        // 设置样式
        QPen joint1Pen(QColor(255, 106, 40), 1.0); // 橙色边框
        QBrush joint1Brush(QColor(255, 106, 40));  // 橙色填充
        m_joint1Line->setPen(joint1Pen);
        m_joint1Line->setBrush(joint1Brush);
        m_joint1Line->setZValue(200); // 最顶层，确保在所有元素之上
    }

    // ========== 绘制第二关节（L2）：底端圆棒 + 顶端箭头 ==========
    QLineF joint2Line(joint1Pos, endEffectorPos);
    double joint2Angle = std::atan2(joint2Line.dy(), joint2Line.dx()) * 180.0 / M_PI;
    double joint2Length = joint2Line.length();

    // 计算圆棒部分和箭头部分的分界点（圆棒占75%，箭头占25%）
    const double rodRatio = 0.95;
    double rodLength = joint2Length * rodRatio;
    double arrowLength = joint2Length * (1.0 - rodRatio);

    QPainterPath joint2Path;

    // 1. 绘制底端圆棒部分
    QRectF rod2Rect(0, -rodRadius, rodLength, 2 * rodRadius);
    joint2Path.addRoundedRect(rod2Rect, rodRadius, rodRadius);

    // 2. 绘制顶端箭头部分（类似时钟指针：细长且尖锐）
    const qreal arrowBaseWidth = 7.0; // 箭头根部宽度（mm）
    const qreal arrowTipWidth = 2.0;  // 箭头尖端宽度（mm），更尖锐
    QPointF arrowStart(rodLength, 0);
    QPointF arrowTip(joint2Length, 0);

    // 箭头形状：从根部到尖端逐渐变细
    QPointF arrowLeftBase(rodLength, -arrowBaseWidth / 2);
    QPointF arrowRightBase(rodLength, arrowBaseWidth / 2);
    QPointF arrowLeftTip(joint2Length - arrowLength * 0.15, -arrowTipWidth / 2);
    QPointF arrowRightTip(joint2Length - arrowLength * 0.15, arrowTipWidth / 2);

    // 箭头路径：形成尖锐的三角形指针
    joint2Path.moveTo(arrowStart);
    joint2Path.lineTo(arrowLeftBase);
    joint2Path.lineTo(arrowLeftTip);
    joint2Path.lineTo(arrowTip);
    joint2Path.lineTo(arrowRightTip);
    joint2Path.lineTo(arrowRightBase);
    joint2Path.lineTo(arrowStart);
    joint2Path.closeSubpath();

    m_joint2Line = m_tablescene->addPath(joint2Path);
    if (m_joint2Line)
    {
        // 设置位置和旋转
        m_joint2Line->setPos(joint1Pos);
        m_joint2Line->setRotation(joint2Angle);
        // 设置样式
        QPen joint2Pen(QColor(255, 106, 40), 1.0); // 橙色边框
        QBrush joint2Brush(QColor(255, 106, 40));  // 橙色填充
        m_joint2Line->setPen(joint2Pen);
        m_joint2Line->setBrush(joint2Brush);
        m_joint2Line->setZValue(200); // 最顶层，确保在所有元素之上
    }

    // 绘制关节点（圆形标记）
    const qreal jointRadius = 5.0;
    const qreal GreenRadius = 2.0;
    QPen jointPointPen(Qt::black, 2.0);
    QPen jointGreenPointPen(Qt::black, 1.5);
    QBrush jointPointBrush(Qt::red);

    // 基座关节点
    m_baseJoint = m_tablescene->addEllipse(
        basePos.x() - jointRadius,
        basePos.y() - jointRadius,
        2 * jointRadius,
        2 * jointRadius,
        jointPointPen,
        jointPointBrush);
    if (m_baseJoint)
    {
        m_baseJoint->setZValue(201); // 最顶层，略高于关节线条
    }

    // 中间关节点（第一关节末端）
    QBrush middleJointBrush(Qt::yellow);
    m_middleJoint = m_tablescene->addEllipse(
        joint1Pos.x() - jointRadius,
        joint1Pos.y() - jointRadius,
        2 * jointRadius,
        2 * jointRadius,
        jointPointPen,
        middleJointBrush);
    if (m_middleJoint)
    {
        m_middleJoint->setZValue(201); // 最顶层，略高于关节线条
    }

    // 末端执行器
    QBrush endEffectorBrush(Qt::green);
    m_endEffector = m_tablescene->addEllipse(
        endEffectorPos.x() - GreenRadius * 1.5,
        endEffectorPos.y() - GreenRadius * 1.5,
        2 * GreenRadius * 1.5,
        2 * GreenRadius * 1.5,
        jointGreenPointPen,
        endEffectorBrush);
    if (m_endEffector)
    {
        m_endEffector->setZValue(201); // 最顶层，略高于关节线条
    }

    // ========== 绘制末端执行器坐标显示和虚线指示 ==========
    // 1. 绘制坐标文本（实时显示x, y坐标）
    QString coordText = QString("X: %1 mm\nY: %2 mm")
                            .arg(endEffectorPos.x(), 0, 'f', 2)
                            .arg(endEffectorPos.y(), 0, 'f', 2);
    m_endEffectorCoordText = m_tablescene->addText(coordText);
    if (m_endEffectorCoordText)
    {
        // 设置文本样式
        QFont coordFont("Arial", 10, QFont::Bold);
        m_endEffectorCoordText->setFont(coordFont);
        m_endEffectorCoordText->setDefaultTextColor(Qt::blue);

        // 设置文本位置：在末端执行器右上方
        QPointF textOffset(15.0, -25.0); // 偏移量，避免遮挡
        m_endEffectorCoordText->setPos(endEffectorPos + textOffset);

        // 设置Z值，确保在关节动画之上
        m_endEffectorCoordText->setZValue(202);

        // 文本不随视图缩放/翻转变化
        m_endEffectorCoordText->setFlag(QGraphicsItem::ItemIgnoresTransformations);
    }

    // 2. 绘制指向X轴的蓝色虚线（从末端执行器到X轴）
    QPointF xAxisPoint(endEffectorPos.x(), 0.0); // X轴上的点
    QPen xAxisPen(Qt::blue, 1.0);
    xAxisPen.setStyle(Qt::DashLine);
    m_endEffectorXLine = m_tablescene->addLine(
        QLineF(endEffectorPos, xAxisPoint),
        xAxisPen);
    if (m_endEffectorXLine)
    {
        m_endEffectorXLine->setZValue(199); // 略低于关节动画，但高于其他元素
    }

    // 3. 绘制指向Y轴的蓝色虚线（从末端执行器到Y轴）
    QPointF yAxisPoint(0.0, endEffectorPos.y()); // Y轴上的点
    QPen yAxisPen(Qt::blue, 1.0);
    yAxisPen.setStyle(Qt::DashLine);
    m_endEffectorYLine = m_tablescene->addLine(
        QLineF(endEffectorPos, yAxisPoint),
        yAxisPen);
    if (m_endEffectorYLine)
    {
        m_endEffectorYLine->setZValue(199); // 略低于关节动画，但高于其他元素
    }
}

void MainWindow::onUpdatePredictedData(double angleDeg, double altitude)
{
    m_predictedAngleDeg = angleDeg;
    m_predictedAltitude = altitude;
}

void MainWindow::onResendingStateChanged(bool isResending)
{
    m_isResending = isResending;
    if (isResending)
    {
        ShowLog(tr("重传状态：正在重传，999已暂停"), log_color_blue);
    }
    else
    {
        ShowLog(tr("重传状态：重传完成，999已恢复"), log_color_green);
    }
}

void MainWindow::drawWorkspaceArcs(double L1, double L2, bool fastMode)
{
    auto removePath = [&](QGraphicsPathItem *&item)
    {
        if (!item)
        {
            return;
        }
        m_tablescene->removeItem(item);
        delete item;
        item = nullptr;
    };

    removePath(m_outerArc);
    removePath(m_innerArc);

    if (!m_tablescene)
    {
        return;
    }

    const double deg2rad = M_PI / 180.0;
    const double predictedAngle = m_predictedAngleDeg;
    const double J1Raw = ui ? ui->J1Angle->value() - predictedAngle : 180.0;
    const double J2Raw = ui ? ui->J2Angle->value() - predictedAngle : 180.0;
    const double J1Eff = (std::abs(J1Raw) > 0.1) ? J1Raw : 180.0;
    const double J2Eff = (std::abs(J2Raw) > 0.1) ? J2Raw : 180.0;

    // 计算当前的角度限制
    double t1_min = -J1Eff * deg2rad;
    double t1_max = J1Eff * deg2rad;
    double t2_min = -J2Eff * deg2rad;
    double t2_max = J2Eff * deg2rad;

    std::unique_ptr<ScaraRobotEnhanced> tempRobot;
    ScaraRobotEnhanced *workspaceRobot = robot;

    if (!workspaceRobot)
    {
        // 如果 robot 不存在，创建临时机器人对象
        tempRobot = std::make_unique<ScaraRobotEnhanced>(
            L1, L2, Orientation::Y_PLUS,
            t1_min, t1_max, t2_min, t2_max,
            0.0349, M_PI / 2, this);
        workspaceRobot = tempRobot.get();
    }
    else
    {
        // 如果 robot 存在，检查杆长是否变化
        // 如果杆长变化了，创建临时机器人对象用于工作空间计算
        // 如果杆长没变化，只更新角度限制
        const double eps = 1e-6;
        bool linkLengthChanged = (std::abs(workspaceRobot->getL1() - L1) > eps) ||
                                 (std::abs(workspaceRobot->getL2() - L2) > eps);

        if (linkLengthChanged)
        {
            // 杆长变化了，创建临时机器人对象
            tempRobot = std::make_unique<ScaraRobotEnhanced>(
                L1, L2, Orientation::Y_PLUS,
                t1_min, t1_max, t2_min, t2_max,
                0.0349, M_PI / 2, this);
            workspaceRobot = tempRobot.get();
        }
        else
        {
            // 杆长没变化，只更新角度限制
            workspaceRobot->SetAngel(t1_min, t1_max, t2_min, t2_max, 0.0349, M_PI / 2);
        }
    }

    // 快速模式下降低采样，提升刷新速度
    const int radialSamples = fastMode ? 240 : 720;
    const int searchIterations = fastMode ? 14 : 22;

    const auto shape = workspaceRobot->buildWorkspaceShape(radialSamples, searchIterations);

    QPen boundaryPen(QColor(120, 120, 120));
    boundaryPen.setWidthF(1.2);
    boundaryPen.setStyle(Qt::DashLine);

    m_workspaceReachablePath = shape.reachablePath;
    m_workspaceForbiddenPath = shape.forbiddenPath;
    m_workspaceAngleForbiddenPath = shape.angleForbiddenPath;

    // 可达区域（浅蓝填充，灰色虚线边界，内部孔洞镂空）
    if (!m_workspaceReachablePath.isEmpty())
    {
        m_outerArc = m_tablescene->addPath(m_workspaceReachablePath, boundaryPen);
        m_outerArc->setBrush(QColor(190, 220, 255, 70));
        m_outerArc->setZValue(1);
    }

    // 内部不可达区域（实心红色填充）
    if (!m_workspaceForbiddenPath.isEmpty())
    {
        QPen forbiddenPen(Qt::NoPen);
        m_innerArc = m_tablescene->addPath(m_workspaceForbiddenPath, forbiddenPen);
        m_innerArc->setBrush(QColor(220, 60, 60, 140));
        m_innerArc->setZValue(2);
    }

    // 角度限制不可达区域（深蓝色填充，不可规划）
    if (!m_workspaceAngleForbiddenPath.isEmpty())
    {
        QPen angleForbiddenPen(Qt::NoPen);
        m_angleForbiddenArc = m_tablescene->addPath(m_workspaceAngleForbiddenPath, angleForbiddenPen);
        m_angleForbiddenArc->setBrush(QColor(50, 100, 200, 150)); // 深蓝色半透明填充
        m_angleForbiddenArc->setZValue(3);                        // 在可达区域和内部不可达区域之上
    }

    // 加载屏蔽圆参数（如果存在）并绘制
    loadBlockCirclesConfig(true);
}

void MainWindow::drawAngleLimitWorkspace(double L1, double L2,
                                         double theta1_current, double theta2_current,
                                         bool fastMode)
{
    ShowLog(QString("[drawAngleLimitWorkspace] 函数开始执行，参数: L1=%.2f, L2=%.2f, θ1=%.2f°, θ2=%.2f°, fastMode=%1")
            .arg(L1).arg(L2)
            .arg(theta1_current * 180.0 / M_PI, 0, 'f', 2)
            .arg(theta2_current * 180.0 / M_PI, 0, 'f', 2)
            .arg(fastMode ? "true" : "false"),
            log_color_blue);

    auto removePath = [&](QGraphicsPathItem *&item)
    {
        if (!item)
        {
            return;
        }
        m_tablescene->removeItem(item);
        delete item;
        item = nullptr;
    };

    ShowLog("[drawAngleLimitWorkspace] 开始移除旧的工作空间图形项...", log_color_blue);
    removePath(m_outerArc);
    removePath(m_innerArc);
    removePath(m_angleForbiddenArc);
    removePath(m_maxLimitArc);
    removePath(m_leftLimitArc);
    removePath(m_rightLimitArc);
    ShowLog("[drawAngleLimitWorkspace] 旧的工作空间图形项已移除", log_color_green);

    if (!m_tablescene)
    {
        ShowLog("[drawAngleLimitWorkspace] 错误：m_tablescene为nullptr，函数退出", log_color_red);
        return;
    }
    
    if (!robot)
    {
        ShowLog("[drawAngleLimitWorkspace] 错误：robot为nullptr，函数退出", log_color_red);
        return;
    }

    // 基于 AngleLimitspaceShapeMax（内部使用 buildWorkspaceShape）计算最大角度限制工作空间
    ShowLog("[drawAngleLimitWorkspace] 开始调用AngleLimitspaceShapeMax计算最大角度限制工作空间...", log_color_blue);
    const int radialSamples = fastMode ? 240 : 720;
    const int searchIterations = fastMode ? 14 : 22;

    ShowLog(QString("[drawAngleLimitWorkspace] 采样参数: radialSamples=%1, searchIterations=%2")
                .arg(radialSamples).arg(searchIterations),
            log_color_blue);

    const auto shape = robot->AngleLimitspaceShapeMax(theta1_current, theta2_current,
                                                      radialSamples, searchIterations);

    ShowLog("[drawAngleLimitWorkspace] AngleLimitspaceShapeMax计算完成", log_color_green);
    ShowLog(QString("[drawAngleLimitWorkspace] 工作空间路径状态: reachablePath.isEmpty()=%1, forbiddenPath.isEmpty()=%2, angleForbiddenPath.isEmpty()=%3")
                .arg(shape.reachablePath.isEmpty() ? "true" : "false")
                .arg(shape.forbiddenPath.isEmpty() ? "true" : "false")
                .arg(shape.angleForbiddenPath.isEmpty() ? "true" : "false"),
            log_color_blue);

    QPen boundaryPen(QColor(120, 120, 120));
    boundaryPen.setWidthF(1.2);
    boundaryPen.setStyle(Qt::DashLine);

    m_workspaceReachablePath = shape.reachablePath;
    m_workspaceForbiddenPath = shape.forbiddenPath;
    m_workspaceAngleForbiddenPath = shape.angleForbiddenPath;

    // 可达区域（浅蓝填充，灰色虚线边界，内部孔洞镂空）
    if (!m_workspaceReachablePath.isEmpty())
    {
        ShowLog("[drawAngleLimitWorkspace] 添加可达区域路径到场景...", log_color_blue);
        m_outerArc = m_tablescene->addPath(m_workspaceReachablePath, boundaryPen);
        m_outerArc->setBrush(QColor(190, 220, 255, 70));
        m_outerArc->setZValue(1);
        ShowLog("[drawAngleLimitWorkspace] 可达区域路径已添加", log_color_green);
    }
    else
    {
        ShowLog("[drawAngleLimitWorkspace] 警告：可达区域路径为空，未添加", log_color_green);
    }

    // 内部不可达区域（实心红色填充）
    if (!m_workspaceForbiddenPath.isEmpty())
    {
        ShowLog("[drawAngleLimitWorkspace] 添加内部不可达区域路径到场景...", log_color_blue);
        QPen forbiddenPen(Qt::NoPen);
        m_innerArc = m_tablescene->addPath(m_workspaceForbiddenPath, forbiddenPen);
        m_innerArc->setBrush(QColor(220, 60, 60, 140));
        m_innerArc->setZValue(2);
        ShowLog("[drawAngleLimitWorkspace] 内部不可达区域路径已添加", log_color_green);
    }
    else
    {
        ShowLog("[drawAngleLimitWorkspace] 内部不可达区域路径为空，未添加", log_color_blue);
    }

    // 角度限制不可达区域（深蓝色填充，不可规划）
    if (!m_workspaceAngleForbiddenPath.isEmpty())
    {
        ShowLog("[drawAngleLimitWorkspace] 添加角度限制不可达区域路径到场景...", log_color_blue);
        QPen angleForbiddenPen(Qt::NoPen);
        m_angleForbiddenArc = m_tablescene->addPath(m_workspaceAngleForbiddenPath, angleForbiddenPen);
        m_angleForbiddenArc->setBrush(QColor(50, 100, 200, 150)); // 深蓝色半透明填充
        m_angleForbiddenArc->setZValue(3);                        // 在可达区域和内部不可达区域之上
        ShowLog("[drawAngleLimitWorkspace] 角度限制不可达区域路径已添加", log_color_green);
    }
    else
    {
        ShowLog("[drawAngleLimitWorkspace] 角度限制不可达区域路径为空，未添加", log_color_blue);
    }

    // 在最大工作空间基础上叠加关节极限圆弧
    drawJointLimitArcsOnly(L1, L2, theta1_current, theta2_current);

    ShowLog("[drawAngleLimitWorkspace] 函数执行完成", log_color_green);
}

void MainWindow::drawJointLimitArcsOnly(double L1, double L2,
                                        double theta1_current, double theta2_current)
{
    Q_UNUSED(L1);
    Q_UNUSED(L2);

    if (!m_tablescene || !robot)
    {
        return;
    }

    // 清理旧的圆弧显示
    auto removePath = [&](QGraphicsPathItem *&item)
    {
        if (!item)
        {
            return;
        }
        m_tablescene->removeItem(item);
        delete item;
        item = nullptr;
    };
    removePath(m_leftLimitArc);
    removePath(m_rightLimitArc);
    removePath(m_postureForbiddenArc);
    removePath(m_rectAngleForbiddenArc);

    // 叠加基于 ui->J1Angle / ui->J2Angle 的关节1极限圆弧：
    // 当关节1到达 ±J1Angle 时，关节2 在 [-J2Angle, J2Angle] 范围内扫过形成两条圆弧。
    m_postureForbiddenPath = QPainterPath(); // 先清空姿态屏蔽区域
    m_rectAngleForbiddenPath = QPainterPath(); // 先清空矩形限制内的角度屏蔽区域

    const double J1LimitDeg = ui ? ui->J1Angle->value() : 180.0;
    const double J2LimitDeg = ui ? ui->J2Angle->value() : 180.0;
    const double J1AbsDeg = std::abs(J1LimitDeg);
    const double J2AbsDeg = std::abs(J2LimitDeg);

    const double deg2rad = M_PI / 180.0;
    const double J1LimitRad = J1AbsDeg * deg2rad;
    const double J2LimitRad = J2AbsDeg * deg2rad;

    if (J1LimitRad <= 1e-6 || J2LimitRad <= 1e-6)
    {
        ShowLog("[drawJointLimitArcsOnly] J1/J2 限制过小，跳过关节极限圆弧绘制", log_color_blue);
        return;
    }

    auto buildArcPath = [&](double j1Sign) -> QPainterPath
    {
        QPainterPath path;
        bool first = true;
        const int samples = 180; // 采样精度
        const double theta1 = j1Sign * J1LimitRad;

        for (int i = -samples; i <= samples; ++i)
        {
            double ratio = static_cast<double>(i) / samples;
            double theta2 = ratio * J2LimitRad;

            auto positions = robot->forwardKinematics(theta1, theta2);
            const auto &endEffector = positions[1];
            QPointF p(endEffector.x, endEffector.y);

            if (first)
            {
                path.moveTo(p);
                first = false;
            }
            else
            {
                path.lineTo(p);
            }
        }
        return path;
    };

    // 左右两条圆弧：J1 = -J1LimitRad 和 J1 = +J1LimitRad
    QPainterPath leftArcPath = buildArcPath(-1.0);
    QPainterPath rightArcPath = buildArcPath(1.0);

    const bool isElbowDown = (theta2_current <= 0.0); // "<" 姿态：右侧为禁区；">" 姿态：左侧为禁区

    // 创建填充区域：从原点到圆弧的扇形区域
    auto createFilledRegion = [](const QPainterPath& arcPath, bool isLeft) -> QPainterPath
    {
        QPainterPath filledPath;
        QPointF origin(0.0, 0.0);
        
        // 获取圆弧的起点和终点
        QPointF startPoint = arcPath.pointAtPercent(0.0);
        QPointF endPoint = arcPath.pointAtPercent(1.0);
        
        // 创建扇形路径：原点 -> 起点 -> 圆弧 -> 终点 -> 原点
        filledPath.moveTo(origin);
        filledPath.lineTo(startPoint);
        filledPath.addPath(arcPath);
        filledPath.lineTo(origin);
        filledPath.closeSubpath();
        
        return filledPath;
    };

    QPainterPath leftFilledPath = createFilledRegion(leftArcPath, true);
    QPainterPath rightFilledPath = createFilledRegion(rightArcPath, false);

    // 绘制左右两条圆弧（绿色线条）
    // 根据姿态解和是否有矩形限制，决定是否绘制圆弧
    QPen leftPen(QColor(0, 180, 0));
    QPen rightPen(QColor(0, 180, 0));
    leftPen.setWidthF(2.0);
    rightPen.setWidthF(2.0);

    ShowLog("[drawJointLimitArcsOnly] 绘制基于J1/J2的关节极限圆弧...", log_color_blue);

    // 根据姿态解绘制红色不可达区域（没有矩形限制时）
    // "<" 姿态：右半圆弧涂红色并屏蔽不可达
    // ">" 姿态：左半圆弧涂红色并屏蔽不可达
    if (!m_hasRectLimit)
    {
        if (isElbowDown)
        {
            // "<" 姿态：右半圆弧区域为红色不可达区域（全红色，不可点击）
            QPen forbiddenPen(Qt::NoPen);
            m_postureForbiddenArc = m_tablescene->addPath(rightFilledPath, forbiddenPen);
            m_postureForbiddenArc->setBrush(QColor(220, 60, 60, 180)); // 红色半透明填充
            m_postureForbiddenArc->setZValue(3.5); // 在圆弧下方但在工作空间上方

            m_postureForbiddenPath = rightFilledPath; // 用于点击判定
            ShowLog("[drawJointLimitArcsOnly] \"<\"姿态：右半圆弧区域涂红色并屏蔽不可达", log_color_blue);
        }
        else
        {
            // ">" 姿态：左半圆弧区域为红色不可达区域（全红色，不可点击）
            QPen forbiddenPen(Qt::NoPen);
            m_postureForbiddenArc = m_tablescene->addPath(leftFilledPath, forbiddenPen);
            m_postureForbiddenArc->setBrush(QColor(220, 60, 60, 180)); // 红色半透明填充
            m_postureForbiddenArc->setZValue(3.5); // 在圆弧下方但在工作空间上方

            m_postureForbiddenPath = leftFilledPath; // 用于点击判定
            ShowLog("[drawJointLimitArcsOnly] \">\"姿态：左半圆弧区域涂红色并屏蔽不可达", log_color_blue);
        }
    }
    else
    {
        // 有矩形限制时，清空姿态屏蔽路径（由矩形限制内的角度限制处理）
        m_postureForbiddenPath = QPainterPath(); // 清空姿态屏蔽路径
    }

    // 如果有矩形限制，在矩形限制内也应用角度限制
    if (m_hasRectLimit && !m_rectLimitBounds.isEmpty())
    {
        ShowLog("[drawJointLimitArcsOnly] 检测到矩形限制，开始计算矩形内的角度限制...", log_color_blue);

        // 调用新函数绘制矩形限制下的圆弧，传入左右圆弧的填充路径
        drawRectCornerArcs(L1, L2, theta1_current, theta2_current, isElbowDown, leftFilledPath, rightFilledPath);
    }
    else
    {
        ShowLog("[drawJointLimitArcsOnly] 未检测到矩形限制，跳过矩形限制内的角度限制计算", log_color_blue);
    }
}

void MainWindow::drawRectCornerArcs(double L1, double L2,
                                     double theta1_current, double theta2_current,
                                     bool isElbowDown,
                                     const QPainterPath& leftFilledPath,
                                     const QPainterPath& rightFilledPath)
{
    Q_UNUSED(theta1_current);
    Q_UNUSED(theta2_current);
    Q_UNUSED(L1);
    Q_UNUSED(L2);

    if (!m_tablescene || !robot || !m_hasRectLimit || m_rectLimitBounds.isEmpty())
    {
        return;
    }

    ShowLog(QString("[drawRectCornerArcs] 开始绘制矩形限制下的圆弧，姿态=%1")
            .arg(isElbowDown ? "\"<\"" : "\">\""),
            log_color_blue);

    // 清理旧的图形元素
    auto cleanupGraphicsItem = [this](QGraphicsPathItem*& item) {
        if (item) {
            m_tablescene->removeItem(item);
            delete item;
            item = nullptr;
        }
    };

    cleanupGraphicsItem(m_rectAngleForbiddenArc);
    cleanupGraphicsItem(m_rectBottomRedForbiddenArc);
    cleanupGraphicsItem(m_rectBetweenArcsBlueArc);
    cleanupGraphicsItem(m_rectLeftArc);
    cleanupGraphicsItem(m_rectRightArc);

    m_rectAngleForbiddenPath = QPainterPath();
    m_rectBottomRedForbiddenPath = QPainterPath();
    m_rectBetweenArcsBluePath = QPainterPath();

    // ============================================================================
    // 将无矩形限制时生成的左右两条圆弧（绿色圆弧）涂成蓝色作为不可达区域
    // 直接使用传入的 leftFilledPath 和 rightFilledPath（扇形区域）
    // ============================================================================

    QPainterPath blueFilledPath;

    // 合并左右两条圆弧的扇形区域
    if (!leftFilledPath.isEmpty() && !rightFilledPath.isEmpty())
    {
        blueFilledPath = leftFilledPath.united(rightFilledPath);
        ShowLog(QString("[drawRectCornerArcs] 姿态=%1，已合并左右两条圆弧扇形区域作为蓝色不可达区域")
                .arg(isElbowDown ? "\"<\"" : "\">\""), log_color_blue);
    }
    else if (!leftFilledPath.isEmpty())
    {
        blueFilledPath = leftFilledPath;
        ShowLog("[drawRectCornerArcs] 仅使用左侧圆弧扇形区域", log_color_blue);
    }
    else if (!rightFilledPath.isEmpty())
    {
        blueFilledPath = rightFilledPath;
        ShowLog("[drawRectCornerArcs] 仅使用右侧圆弧扇形区域", log_color_blue);
    }
    else
    {
        ShowLog("[drawRectCornerArcs] 警告：左右圆弧路径均为空", log_color_red);
    }

    // 绘制蓝色填充区域
    if (!blueFilledPath.isEmpty())
    {
        QPen pen(Qt::NoPen);
        m_rectAngleForbiddenArc = m_tablescene->addPath(blueFilledPath, pen);
        m_rectAngleForbiddenArc->setBrush(QColor(50, 100, 200, 150));
        m_rectAngleForbiddenArc->setZValue(3.6);
        m_rectAngleForbiddenPath = blueFilledPath;

        ShowLog(QString("[drawRectCornerArcs] 已绘制蓝色不可达区域（矩形内圆弧 + 矩形外工作空间），姿态=%1")
                .arg(isElbowDown ? "\"<\"" : "\">\""),
                log_color_green);
    }
}

bool MainWindow::isPointInWorkspaceLimit(const QPointF &point) const
{
    // 先按可达区域判定：必须在可达路径内，且不在红色奇解区域，且不在深蓝色角度限制不可达区域，
    // 且不在由姿态解屏蔽的关节极限圆弧带内
    if (!m_workspaceReachablePath.isEmpty())
    {
        const bool insideReachable = m_workspaceReachablePath.contains(point);
        const bool insideForbidden = !m_workspaceForbiddenPath.isEmpty() &&
                                     m_workspaceForbiddenPath.contains(point);
        const bool insideAngleForbidden = !m_workspaceAngleForbiddenPath.isEmpty() &&
                                          m_workspaceAngleForbiddenPath.contains(point);
        const bool insidePostureForbidden = !m_postureForbiddenPath.isEmpty() &&
                                            m_postureForbiddenPath.contains(point);
        const bool insideRectAngleForbidden = !m_rectAngleForbiddenPath.isEmpty() &&
                                              m_rectAngleForbiddenPath.contains(point);
        const bool insideRectBottomRedForbidden = !m_rectBottomRedForbiddenPath.isEmpty() &&
                                                  m_rectBottomRedForbiddenPath.contains(point);
        const bool insideRectBetweenArcsBlue = !m_rectBetweenArcsBluePath.isEmpty() &&
                                              m_rectBetweenArcsBluePath.contains(point);
        // 检查是否在障碍物圆内
        const bool insideBlockCircles = m_hasBlockCircles &&
                                        !m_blockCirclesPath.isEmpty() &&
                                        m_blockCirclesPath.contains(point);

        if (!insideReachable || insideForbidden || insideAngleForbidden || insidePostureForbidden ||
            insideRectAngleForbidden || insideRectBottomRedForbidden || insideRectBetweenArcsBlue ||
            insideBlockCircles)
        {
            return false;
        }
    }
    else
    {
        // 兜底：半径限制（全圆）
        const double r = std::hypot(point.x(), point.y());
        constexpr double rMax = 600.0;
        if (r > rMax + 1e-6)
        {
            return false;
        }

        // 即使没有工作空间路径，也要检查障碍物圆
        if (m_hasBlockCircles && !m_blockCirclesPath.isEmpty() && m_blockCirclesPath.contains(point))
        {
            return false;
        }
    }

    if (!m_hasRectLimit)
    {
        return true;
    }

    // 若存在矩形限制，则点击/轨迹点必须同时满足矩形与半圆，形成交集区域
    return m_rectLimitBounds.contains(point);
}

bool MainWindow::areWaypointsWithinCurrentLimit(const std::vector<Point2D> &waypoints) const
{
    if (!m_hasRectLimit)
    {
        return true;
    }

    for (const auto &pt : waypoints)
    {
        if (!m_rectLimitBounds.contains(QPointF(pt.x, pt.y)))
        {
            return false;
        }
    }
    return true;
}

void MainWindow::FocusChanged(QWidget * /*old*/, QWidget *now)
{
    // 如果在自定义弹窗中，忽略焦点变化
    if (m_inCustomDialog || !now)
    {
        return;
    }
    // 检查当前控件是否在自定义弹窗中
    bool isInCustomDialog = false;
    QWidget *parent = now;
    while (parent)
    {
        if (parent->objectName() == "VisionParamDialog")
        {
            isInCustomDialog = true;
            break;
        }
        parent = parent->parentWidget();
    }
    QWidget *inputTarget = resolveInputWidget(now);
    if (!inputTarget)
    {
        return;
    }

    // 检查控件是否被屏蔽键盘
    if (isKeyboardBlocked(inputTarget))
    {
        return;
    }

    bool isValidType =
        qobject_cast<QLineEdit *>(inputTarget) ||
        qobject_cast<QSpinBox *>(inputTarget) ||
        qobject_cast<QDoubleSpinBox *>(inputTarget);

    // 焦点在键盘内部或其他窗口时不处理
    // （resolveInputWidget 已经过滤，此处判断仅为双保险）
    if (!isValidType)
    {
        return;
    }

    // 只有当控件在主窗口且是有效类型时才显示全局键盘
    if (isValidType && !isInCustomDialog)
    {
        if (m_suppressKeyboardFocus)
        {
            return;
        }

        if (m_numberKeyboardDialog &&
            m_numberKeyboardDialog->isVisible() &&
            m_lastKeyboardTarget == inputTarget)
        {
            return;
        }
        qDebug() << "[INFO] 焦点进入输入控件，准备弹出软键盘";
        ShowKeyboard(inputTarget);
    }
}

/**
 * @brief 从任意子控件溯源到真正需要弹出全局软键盘的输入框。
 *        这是应用级别的入口，所有需要软键盘的地方都复用该逻辑，
 *        统一过滤掉自定义弹窗、键盘自身等场景，防止误触发。
 */
QWidget *MainWindow::resolveInputWidget(QWidget *widget) const
{
    if (!widget || m_inCustomDialog)
    {
        return nullptr;
    }

    QWidget *candidate = widget;
    while (candidate && !AeaQt::NumberKeyboardDialog::isInputWidget(candidate))
    {
        candidate = candidate->parentWidget();
    }

    if (!candidate)
    {
        return nullptr;
    }

    QWidget *parent = candidate;
    while (parent)
    {
        if (parent->objectName() == "VisionParamDialog")
        {
            return nullptr;
        }
        parent = parent->parentWidget();
    }

    if (m_numberKeyboardDialog &&
        (candidate == m_numberKeyboardDialog ||
         m_numberKeyboardDialog->isAncestorOf(candidate)))
    {
        return nullptr;
    }

    return candidate;
}

void MainWindow::ShowKeyboard(QWidget *target)
{
    if (target)
    {
        m_lastKeyboardTarget = target;
        m_numberKeyboardDialog->setTargetWidget(target);
        m_numberKeyboardDialog->show();
    }
    else
    {
        qDebug() << "ShowKeyboard: target is null";
    }
}

// 键盘屏蔽功能实现
void MainWindow::addKeyboardBlockedWidget(QWidget *widget)
{
    if (!widget)
    {
        qDebug() << "[WARN] addKeyboardBlockedWidget: widget is null";
        return;
    }

    // 检查是否已经存在
    if (m_keyboardBlockedWidgets.contains(widget))
    {
        qDebug() << "[INFO] 控件已在屏蔽列表中:" << widget->objectName();
        return;
    }

    m_keyboardBlockedWidgets.insert(widget);
    QString objName = widget->objectName().isEmpty() ? 
                      QString("(未命名控件，类名: %1)").arg(widget->metaObject()->className()) : 
                      widget->objectName();
    qDebug() << "[INFO] 已屏蔽控件键盘弹出:" << objName;
}

void MainWindow::removeKeyboardBlockedWidget(QWidget *widget)
{
    if (widget)
    {
        m_keyboardBlockedWidgets.remove(widget);
        qDebug() << "[INFO] 已移除控件键盘屏蔽:" << widget->objectName();
    }
}

bool MainWindow::isKeyboardBlocked(QWidget *widget) const
{
    if (!widget)
    {
        return false;
    }

    // 检查控件本身是否在屏蔽列表中
    if (m_keyboardBlockedWidgets.contains(widget))
    {
        QString objName = widget->objectName().isEmpty() ? 
                          QString("(未命名控件，类名: %1)").arg(widget->metaObject()->className()) : 
                          widget->objectName();
        qDebug() << "[DEBUG] 控件被屏蔽（直接匹配）:" << objName;
        return true;
    }

    // 检查控件的父控件是否在屏蔽列表中（向上遍历）
    QWidget *parent = widget->parentWidget();
    int depth = 0;
    while (parent && depth < 10) // 限制遍历深度，防止无限循环
    {
        if (m_keyboardBlockedWidgets.contains(parent))
        {
            QString objName = widget->objectName().isEmpty() ? 
                              QString("(未命名控件，类名: %1)").arg(widget->metaObject()->className()) : 
                              widget->objectName();
            QString parentName = parent->objectName().isEmpty() ? 
                                 QString("(未命名父控件，类名: %1)").arg(parent->metaObject()->className()) : 
                                 parent->objectName();
            qDebug() << "[DEBUG] 控件被屏蔽（父控件匹配，深度:" << depth << "):" 
                     << objName << "-> 父控件:" << parentName;
            return true;
        }
        parent = parent->parentWidget();
        depth++;
    }

    return false;
}


void MainWindow::InitYOLO()
{
#ifdef SCARA_WITH_SEGMENTATION
    const QString modelPath = qEnvironmentVariable("SCARA_MODEL_PATH");
    const QString labelPath = qEnvironmentVariable("SCARA_LABELS_PATH", QString(PROJECT_SOURCE_PATH) + "/labels/class_labels.txt");
    // 检查模型文件是否存在
    QFile modelFile(modelPath);
    if (!modelFile.exists())
    {
        QString errorMsg = QString("模型文件不存在: %1").arg(modelPath);
        ShowLog(errorMsg, log_color_red);
        qDebug() << errorMsg;
        return;
    }

    // 加载模型 -- CPU版本
    bool modelOk = m_yoloProcessor->InitModel(modelPath.toStdString(), false);
    if (!modelOk)
    {
        ShowLog("YOLO分割模型加载失败", log_color_red);
        qDebug() << "模型加载失败";
        return;
    }

    // 加载标签
    QFile labelFile(labelPath);
    if (!labelFile.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        ShowLog("YOLO标签文件加载失败", log_color_red);
        return;
    }

    QStringList labels;
    while (!labelFile.atEnd())
    {
        QByteArray line = labelFile.readLine();
        QString s = QString::fromUtf8(line).trimmed();
        if (!s.isEmpty())
        {
            labels.append(s);
        }
    }
    labelFile.close();

    // 转换为std::vector<std::string>并设置标签
    std::vector<std::string> cls;
    cls.reserve(labels.size());
    for (const QString &qs : labels)
    {
        cls.push_back(qs.toStdString());
    }
    m_yoloProcessor->SetClassLabels(cls);

    // 设置检测阈值（置信度阈值、NMS阈值、掩码阈值）
    // YOLOSegmentORT的SetThresholds接受百分比值（0-100）
    m_yoloProcessor->SetThresholds(conf_threshold_ * 100.0f, iou_threshold_, 0.5f);

    ShowLog(QString("YOLO分割模型和标签已加载，共 %1 类").arg(labels.size()), log_color_green);
#else
    ShowLog(tr("当前构建未启用可选的实例分割模块。"), log_color_red);

#endif
}

void MainWindow::DestructYOLO()
{
#ifdef SCARA_WITH_SEGMENTATION
    if (m_yoloProcessor)
    {
        delete m_yoloProcessor;
        m_yoloProcessor = nullptr;
    }
#endif
}

void MainWindow::YOLOModelInference()
{
#ifdef SCARA_WITH_SEGMENTATION
    // 检查YOLO处理器是否已初始化
    if (!m_yoloProcessor || !m_yoloProcessor->IsModelLoaded())
    {
        ShowLog("错误：YOLO模型未加载，请先初始化模型", log_color_red);
        return;
    }

    // 优先级1：尝试获取相机拍摄的图像
    if (m_camerar != nullptr)
    {
        QImage* imgPtr = m_camerar->GetImg();
        if (imgPtr && !imgPtr->isNull())
        {
            // 将QImage转换为cv::Mat
            current_image_ = QImageToCvMat(*imgPtr);
            ShowLog(tr("使用相机拍摄的图像进行推理"), log_color_green);
        }
    }
    
    // 检查图像是否为空
    if (current_image_.empty())
    {
        ShowLog("错误：当前图像为空，无法进行推理", log_color_red);
        return;
    }

    ShowLog("开始YOLO分割检测...", log_color_green);

    // 设置等待光标
    QApplication::setOverrideCursor(Qt::WaitCursor);

    // 清空之前的结果
    results.clear();

    // 直接调用DetectAndSegment方法进行检测和分割
    bool success = m_yoloProcessor->DetectAndSegment(current_image_, results);
    
    // 恢复光标
    QApplication::restoreOverrideCursor();

    if (!success)
    {
        ShowLog("YOLO分割检测失败", log_color_red);
        return;
    }

    // 在图像上绘制检测结果
    cv::Mat result_image = current_image_.clone();
    m_yoloProcessor->DrawSegmentResults(result_image, results);

    // 显示绘制后的结果图像
    displayImage(result_image, QString("YOLO分割检测结果 - 检测到 %1 个目标").arg(results.size()));

    // 打印检测结果信息
    if (results.empty())
    {
        ShowLog("YOLO推理完成 - 未检测到目标", log_color_green);
    }
    else
    {
        // 打印总体信息
        ShowLog(QString("YOLO推理完成 - 检测到 %1 个目标 (置信度阈值: %2, NMS阈值: %3)")
                    .arg(results.size())
                    .arg(conf_threshold_, 0, 'f', 2)
                    .arg(iou_threshold_, 0, 'f', 2),
                log_color_green);

        // 打印每个检测结果的详细信息
        for (size_t i = 0; i < results.size(); ++i)
        {
            const auto &result = results[i];

            // 计算边界框中心坐标
            int centerX = result.boundingBox.x + result.boundingBox.width / 2;
            int centerY = result.boundingBox.y + result.boundingBox.height / 2;

            // 格式化检测结果信息
            QString resultInfo = QString("目标 %1: 类别=%2, 置信度=%3, 中心坐标=(%4,%5), 边界框=[x:%6,y:%7,w:%8,h:%9]")
                                     .arg(i + 1)
                                     .arg(QString::fromStdString(result.className))
                                     .arg(result.confidence, 0, 'f', 3)
                                     .arg(centerX)
                                     .arg(centerY)
                                     .arg(result.boundingBox.x)
                                     .arg(result.boundingBox.y)
                                     .arg(result.boundingBox.width)
                                     .arg(result.boundingBox.height);

            // 如果有角度信息，添加到结果中
            if (result.angle != 0.0f)
            {
                resultInfo += QString(", 角度=%1°").arg(result.angle, 0, 'f', 2);
            }

            // 如果有掩码，添加到结果中
            if (!result.mask.empty())
            {
                resultInfo += ", 掩码=已生成";
            }

            // 如果是特定类别，计算机械坐标
            if (result.className == "DEG_BLACK" || result.className == "DEG_BLUE" || 
                result.className == "DEG_W1" || result.className == "DEG_W2")
            {
                if (m_px2rb.valid)
                {
                    // 将像素中心坐标转换为机械坐标
                    QPointF pixelCenter(centerX, centerY);
                    QPointF robotCoord = m_px2rb.map(pixelCenter);
                    
                    resultInfo += QString(", 机械坐标=(%1, %2) mm")
                                 .arg(robotCoord.x(), 0, 'f', 3)
                                 .arg(robotCoord.y(), 0, 'f', 3);
                    
                    ShowLog(QString("检测到%1 - 像素坐标: (%2, %3), 机械坐标: (%4, %5) mm, 角度: %6°")
                            .arg(QString::fromStdString(result.className))
                            .arg(centerX)
                            .arg(centerY)
                            .arg(robotCoord.x(), 0, 'f', 3)
                            .arg(robotCoord.y(), 0, 'f', 3)
                            .arg(result.angle, 0, 'f', 2),
                            log_color_blue);
                }
                else
                {
                    resultInfo += ", [警告: 像素到机械坐标映射未标定]";
                    ShowLog(QString("检测到%1，但像素到机械坐标映射未标定，无法计算机械坐标")
                            .arg(QString::fromStdString(result.className)),
                            log_color_red);
                }
            }
            ShowLog(resultInfo, log_color_green);
        }
    }
#else
    ShowLog(tr("当前构建未启用可选的实例分割模块。"), log_color_red);

#endif
}

// onYOLOPreprocessFinished 函数已删除，现在直接使用同步的 DetectAndSegment 方法

float MainWindow::CalculateAngleFromObbPts(const std::array<cv::Point2f, 4>& obbPts)
{
    // 计算OBB的长边方向作为角度基准
    // 使用前两个点计算第一条边的方向
    cv::Point2f vec1 = obbPts[1] - obbPts[0];
    cv::Point2f vec2 = obbPts[3] - obbPts[0];
    
    // 选择较长的边作为主方向
    float len1 = cv::norm(vec1);
    float len2 = cv::norm(vec2);
    
    cv::Point2f mainVec = (len1 > len2) ? vec1 : vec2;
    
    // 计算角度（atan2返回弧度，转换为度）
    float angleRad = std::atan2(mainVec.y, mainVec.x);
    float angleDeg = angleRad * 180.0f / CV_PI;
    
    // 归一化角度到[-90, 90]范围
    while (angleDeg > 90.0f) angleDeg -= 180.0f;
    while (angleDeg < -90.0f) angleDeg += 180.0f;
    
    return angleDeg;
}

void MainWindow::Anglecaculate()
{
#ifdef SCARA_WITH_SEGMENTATION
    // 检查是否有检测结果
    if (results.empty())
    {
        ShowLog("错误：没有检测结果，请先进行YOLO推理", log_color_red);
        return;
    }

    // 筛选包含角度信息的检测结果
    int angleCount = 0;
    QStringList angleInfoList;

    for (const auto &result : results)
    {
        // 角度信息已包含在 SegmentResult 中
        if (result.angle != 0.0f)
        {
            angleCount++;
            int centerX = result.boundingBox.x + result.boundingBox.width / 2;
            int centerY = result.boundingBox.y + result.boundingBox.height / 2;
            
            QString angleInfo = QString("目标 %1: 类别=%2, 角度=%3°, 中心坐标=(%4,%5)")
                                .arg(angleCount)
                                .arg(QString::fromStdString(result.className))
                                .arg(result.angle, 0, 'f', 2)
                                .arg(centerX)
                                .arg(centerY);
            
            angleInfoList.append(angleInfo);
            ShowLog(angleInfo, log_color_green);
        }
    }

    if (angleCount == 0)
    {
        ShowLog("未找到包含角度信息的检测结果", log_color_red);
        return;
    }

    ShowLog(QString("角度信息提取完成 - 共 %1 个目标包含角度信息").arg(angleCount), log_color_green);
#else
    ShowLog(tr("当前构建未启用可选的实例分割模块。"), log_color_red);

#endif
}

// onAngleCalculationFinished 函数已删除
// 角度信息现在已包含在 SegmentResult 中，不再需要单独的角度计算步骤

void MainWindow::displayImage(const cv::Mat& image, const QString& title)
{
    // 检查图像是否为空
    if (image.empty()) {
        qDebug() << "displayImage: 图像为空";
        ShowLog("显示图像失败：图像为空", log_color_red);
        return;
    }

    // 检查UI是否仍然有效
    if (!ui || !ui->imagegraphicsView)
    {
        qDebug() << "displayImage: UI无效";
        return;
    }

    // 将 cv::Mat 转换为 QImage
    QImage qimage;
    cv::Mat tempImage;

    try {
        if (image.channels() == 3) {
            // BGR转RGB
            cv::Mat rgb;
            cv::cvtColor(image, rgb, cv::COLOR_BGR2RGB);

            // 确保数据连续
            if (!rgb.isContinuous()) {
                rgb = rgb.clone();
            }

            qimage = QImage((const uchar*)rgb.data, rgb.cols, rgb.rows,
                            static_cast<int>(rgb.step), QImage::Format_RGB888);

            // 必须复制数据，因为rgb是局部变量
            qimage = qimage.copy();

        } else if (image.channels() == 1) {
            // 灰度图像
            if (!image.isContinuous()) {
                tempImage = image.clone();
            } else {
                tempImage = image;
            }

            qimage = QImage((const uchar*)tempImage.data, tempImage.cols, tempImage.rows,
                            static_cast<int>(tempImage.step), QImage::Format_Grayscale8);
            qimage = qimage.copy();

        } else if (image.channels() == 4) {
            // RGBA图像
            cv::Mat rgba;
            cv::cvtColor(image, rgba, cv::COLOR_BGRA2RGBA);

            if (!rgba.isContinuous()) {
                rgba = rgba.clone();
            }

            qimage = QImage((const uchar*)rgba.data, rgba.cols, rgba.rows,
                            static_cast<int>(rgba.step), QImage::Format_RGBA8888);
            qimage = qimage.copy();
        } else {
            qDebug() << "displayImage: 不支持的图像格式，通道数:" << image.channels();
            ShowLog(QString("显示图像失败：不支持的图像格式（通道数：%1）").arg(image.channels()), log_color_red);
            return;
        }
    } catch (const cv::Exception& e) {
        qDebug() << "displayImage: OpenCV异常:" << e.what();
        ShowLog(QString("显示图像失败：OpenCV异常 - %1").arg(e.what()), log_color_red);
        return;
    } catch (const std::exception& e) {
        qDebug() << "displayImage: 异常:" << e.what();
        ShowLog(QString("显示图像失败：%1").arg(e.what()), log_color_red);
        return;
    }

    // 检查转换后的QImage是否有效
    if (qimage.isNull()) {
        qDebug() << "displayImage: QImage转换失败";
        ShowLog("显示图像失败：图像格式转换失败", log_color_red);
        return;
    }

    // 在主线程中更新UI（效仿DisplayImg的方式）
    QMetaObject::invokeMethod(this, [this, qimage, title]() {
        // 添加更多保护性检查
        if (!this) {
            qDebug() << "displayImage: MainWindow已销毁";
            return;
        }

        if (!ui || !ui->imagegraphicsView) {
            qDebug() << "displayImage: UI已销毁";
            return;
        }

        // 确保场景已初始化
        if (!m_scene_Camera)
        {
            m_scene_Camera = new QGraphicsScene(this);
            if (!m_scene_Camera) {
                qDebug() << "displayImage: 场景创建失败";
                ShowLog("显示图像失败：无法创建场景", log_color_red);
                return;
            }
            ui->imagegraphicsView->setScene(m_scene_Camera);
            ui->imagegraphicsView->setRenderHint(QPainter::Antialiasing);
        }

        // 检查场景是否仍然有效
        if (!m_scene_Camera) {
            qDebug() << "displayImage: 场景无效";
            return;
        }

        try {
            // 将 QImage 转换为 QPixmap
            QPixmap pixmap = QPixmap::fromImage(qimage);
            if (pixmap.isNull()) {
                qDebug() << "displayImage: QPixmap转换失败";
                ShowLog("显示图像失败：图像格式转换失败", log_color_red);
                return;
            }

            // 安全地检查 pixmapItem 是否仍然有效
            // 通过检查场景的项目列表来验证，而不是直接访问可能已删除的对象
            bool pixmapItemValid = false;
            if (pixmapItem && m_scene_Camera) {
                // 检查 pixmapItem 是否在场景的项目列表中
                QList<QGraphicsItem*> items = m_scene_Camera->items();
                if (items.contains(pixmapItem)) {
                    pixmapItemValid = true;
                } else {
                    // 不在场景中，重置指针
                    pixmapItem = nullptr;
                }
            }

            if (!pixmapItemValid) {
                // pixmapItem 无效或不在当前场景中，需要重新创建
                pixmapItem = nullptr;  // 确保指针为空
                
                // 创建新的 PixmapItem
                pixmapItem = m_scene_Camera->addPixmap(pixmap);
                if (!pixmapItem) {
                    qDebug() << "displayImage: 创建PixmapItem失败";
                    ShowLog("显示图像失败：无法创建图像项", log_color_red);
                    return;
                }
            }
            else
            {
                // pixmapItem 有效，只更新 pixmap
                if (pixmapItem) {
                    pixmapItem->setPixmap(pixmap);
                }
            }

            // 更新视图显示
            if (ui && ui->imagegraphicsView && pixmapItem) {
                ui->imagegraphicsView->fitInView(pixmapItem, Qt::KeepAspectRatio);
                ui->imagegraphicsView->update();
            }

            // 更新状态栏和日志
            if (!title.isEmpty()) {
                statusBar()->showMessage(title, 3000); // 显示3秒
            }
            ShowLog(QString("成功显示图像：%1，尺寸：%2x%3")
                        .arg(title)
                        .arg(qimage.width())
                        .arg(qimage.height()), log_color_green);
        } 
        catch (const std::exception& e) {
            qDebug() << "displayImage异常:" << e.what();
            ShowLog(QString("显示图像异常: %1").arg(e.what()), log_color_red);
            // 发生异常时重置指针，下次重新创建
            pixmapItem = nullptr;
        }
        catch (...) {
            qDebug() << "displayImage: 未知异常";
            ShowLog("显示图像异常：未知错误", log_color_red);
            // 发生异常时重置指针，下次重新创建
            pixmapItem = nullptr;
        }

    }, Qt::QueuedConnection);
}
void MainWindow::displayImage2(const cv::Mat& image, const QString& title)
{
    // 检查图像是否为空
    if (image.empty()) {
        qDebug() << "displayImage: 图像为空";
        ShowLog("显示图像失败：图像为空", log_color_red);
        return;
    }

    // 检查UI是否仍然有效
    if (!ui || !ui->imagegraphicsView)
    {
        qDebug() << "displayImage: UI无效";
        return;
    }

    // 将 cv::Mat 转换为 QImage
    QImage qimage;
    cv::Mat tempImage;

    try {
        if (image.channels() == 3) {
            // BGR转RGB
            cv::Mat rgb;
            cv::cvtColor(image, rgb, cv::COLOR_BGR2RGB);

            // 确保数据连续
            if (!rgb.isContinuous()) {
                rgb = rgb.clone();
            }

            qimage = QImage((const uchar*)rgb.data, rgb.cols, rgb.rows,
                            static_cast<int>(rgb.step), QImage::Format_RGB888);

            // 必须复制数据，因为rgb是局部变量
            qimage = qimage.copy();

        } else if (image.channels() == 1) {
            // 灰度图像
            if (!image.isContinuous()) {
                tempImage = image.clone();
            } else {
                tempImage = image;
            }

            qimage = QImage((const uchar*)tempImage.data, tempImage.cols, tempImage.rows,
                            static_cast<int>(tempImage.step), QImage::Format_Grayscale8);
            qimage = qimage.copy();

        } else if (image.channels() == 4) {
            // RGBA图像
            cv::Mat rgba;
            cv::cvtColor(image, rgba, cv::COLOR_BGRA2RGBA);

            if (!rgba.isContinuous()) {
                rgba = rgba.clone();
            }

            qimage = QImage((const uchar*)rgba.data, rgba.cols, rgba.rows,
                            static_cast<int>(rgba.step), QImage::Format_RGBA8888);
            qimage = qimage.copy();
        } else {
            qDebug() << "displayImage: 不支持的图像格式，通道数:" << image.channels();
            ShowLog(QString("显示图像失败：不支持的图像格式（通道数：%1）").arg(image.channels()), log_color_red);
            return;
        }
    } catch (const cv::Exception& e) {
        qDebug() << "displayImage: OpenCV异常:" << e.what();
        ShowLog(QString("显示图像失败：OpenCV异常 - %1").arg(e.what()), log_color_red);
        return;
    } catch (const std::exception& e) {
        qDebug() << "displayImage: 异常:" << e.what();
        ShowLog(QString("显示图像失败：%1").arg(e.what()), log_color_red);
        return;
    }

    // 检查转换后的QImage是否有效
    if (qimage.isNull()) {
        qDebug() << "displayImage: QImage转换失败";
        ShowLog("显示图像失败：图像格式转换失败", log_color_red);
        return;
    }

    // 在主线程中更新UI（效仿DisplayImg的方式）
    QMetaObject::invokeMethod(this, [this, qimage, title]() {
        // 添加更多保护性检查
        if (!this) {
            qDebug() << "displayImage: MainWindow已销毁";
            return;
        }

        if (!ui || !ui->imagegraphicsView) {
            qDebug() << "displayImage: UI已销毁";
            return;
        }

        // 确保场景已初始化
        if (!m_scene_Camera)
        {
            m_scene_Camera = new QGraphicsScene(this);
            if (!m_scene_Camera) {
                qDebug() << "displayImage: 场景创建失败";
                ShowLog("显示图像失败：无法创建场景", log_color_red);
                return;
            }
            ui->imagegraphicsView->setScene(m_scene_Camera);
            ui->imagegraphicsView->setRenderHint(QPainter::Antialiasing);
        }

        // 检查场景是否仍然有效
        if (!m_scene_Camera) {
            qDebug() << "displayImage: 场景无效";
            return;
        }

        try {
            // 将 QImage 转换为 QPixmap
            QPixmap pixmap = QPixmap::fromImage(qimage);
            if (pixmap.isNull()) {
                qDebug() << "displayImage: QPixmap转换失败";
                ShowLog("显示图像失败：图像格式转换失败", log_color_red);
                return;
            }

            // 安全地检查 pixmapItem 是否仍然有效
            // 通过检查场景的项目列表来验证，而不是直接访问可能已删除的对象
            bool pixmapItemValid = false;
            if (pixmapItem && m_scene_Camera) {
                // 检查 pixmapItem 是否在场景的项目列表中
                QList<QGraphicsItem*> items = m_scene_Camera->items();
                if (items.contains(pixmapItem)) {
                    pixmapItemValid = true;
                } else {
                    // 不在场景中，重置指针
                    pixmapItem = nullptr;
                }
            }

            if (!pixmapItemValid) {
                // pixmapItem 无效或不在当前场景中，需要重新创建
                pixmapItem = nullptr;  // 确保指针为空

                // 创建新的 PixmapItem
                pixmapItem = m_scene_Camera->addPixmap(pixmap);
                if (!pixmapItem) {
                    qDebug() << "displayImage: 创建PixmapItem失败";
                    ShowLog("显示图像失败：无法创建图像项", log_color_red);
                    return;
                }
            }
            else
            {
                // pixmapItem 有效，只更新 pixmap
                if (pixmapItem) {
                    pixmapItem->setPixmap(pixmap);
                }
            }

            // 更新视图显示
            if (ui && ui->imagegraphicsView && pixmapItem) {
                ui->imagegraphicsView->fitInView(pixmapItem, Qt::KeepAspectRatio);
                ui->imagegraphicsView->update();
            }

            // 更新状态栏和日志
            if (!title.isEmpty()) {
                statusBar()->showMessage(title, 3000); // 显示3秒
            }
            ShowLog(QString("成功显示图像：%1，尺寸：%2x%3")
                        .arg(title)
                        .arg(qimage.width())
                        .arg(qimage.height()), log_color_green);
        }
        catch (const std::exception& e) {
            qDebug() << "displayImage异常:" << e.what();
            ShowLog(QString("显示图像异常: %1").arg(e.what()), log_color_red);
            // 发生异常时重置指针，下次重新创建
            pixmapItem = nullptr;
        }
        catch (...) {
            qDebug() << "displayImage: 未知异常";
            ShowLog("显示图像异常：未知错误", log_color_red);
            // 发生异常时重置指针，下次重新创建
            pixmapItem = nullptr;
        }

    }, Qt::QueuedConnection);
}
void MainWindow::BtnStart_clicked() // 启动
{
    QMutexLocker locker(&m_cameraMutex); // 关键同步点
    // 停止现有采集
    if (Creame_Sign)
    {
        ShowLog(tr("停止现有采集..."), log_color_green);
        StopCameraContinuty();
        Creame_Sign = false;
        // 等待线程停止
        QElapsedTimer timer;
        timer.start();
        while (m_camerar->IsThreadRunning() && timer.elapsed() < 500)
        {
            QThread::msleep(10);
        }
    }

    // 连接相机
    if (!m_camerar->m_isCameraOpened || !m_camerar->m_camera)
    {
        if (ConnectCamera() != AC_OK)
        {
            ShowLog(tr("连接相机失败"), log_color_red);
        return;
    }
    }

    // 配置相机
    m_camerar->BMode = 1;
    if (m_camerar->SetCameraParamEnum(Camerar::TriggerMode, m_camerar->BMode) != AC_OK)
    {
        ShowLog(tr("参数设置失败"), log_color_red);
    }
    m_camerar->setMode(1);
    // 启动采集
    auto_start_flag = true;
    if (!m_camerar->IsThreadRunning())
    {
        if (StartCameraContinuty() == AC_OK)
        {
            Creame_Sign = true;
        }
        else
        {
            ShowLog(tr("启动失败"), log_color_red);
        }
    }
}

void MainWindow::BtnStop_clicked()
{
    // 1. 停止相机采集
    if (m_camerar && m_camerar->IsThreadRunning())
    {
        StopCameraContinuty();
    }
    // 2. 清除场景 - 在安全标志保护下
    if (ui->imagegraphicsView)
    {
        ui->imagegraphicsView->scene()->clear();
    }
    // 3. 关闭视觉处理
    auto_start_flag = false;
}
int MainWindow::DisplayImg2()
{
    // 1. 快速安全检查
    if (!m_camerar || !ui->imagegraphicsView_2 || !ui->imagegraphicsView->scene())
    {
        return AC_ERR;
    }

    // 2. 安全标志检查 - 关键点！
    if (!m_imageDisplaySafe)
    {
        return AC_OK;
    }

    // 3. 安全获取图像
    QImage* imgPtr = m_camerar->GetImg();
    if (!imgPtr || imgPtr->isNull())
    {
        return AC_ERR;
    }

    // 4. 创建临时pixmap
    QPixmap pixmap = QPixmap::fromImage(*imgPtr);
    if (pixmap.isNull())
    {
        return AC_ERR;
    }

    // 5. 使用匿名图像项 - 不再使用成员变量
    QGraphicsPixmapItem* tempItem = new QGraphicsPixmapItem(pixmap);

    // 6. 安全添加图像项
    m_imageDisplaySafe = false; // 开始临界区
    m_scene_Camera->clear();    // 清除旧项
    m_scene_Camera->addItem(tempItem);
    ui->imagegraphicsView_2->fitInView(tempItem, Qt::KeepAspectRatio);
    m_imageDisplaySafe = true;  // 结束临界区

    // 7. 立即更新视图
    ui->imagegraphicsView_2->viewport()->update();

    return AC_OK;
}
int MainWindow::DisplayImg()
{
    // 1. 快速安全检查
    if (!m_camerar || !ui->imagegraphicsView || !ui->imagegraphicsView->scene()) {
        return AC_ERR;
    }

    // 2. 安全标志检查 - 关键点！
    if (!m_imageDisplaySafe)
    {
        return AC_OK;
    }

    // 3. 安全获取图像
    QImage* imgPtr = m_camerar->GetImg();
    if (!imgPtr || imgPtr->isNull())
    {
        return AC_ERR;
    }

    // 4. 创建临时pixmap
    QPixmap pixmap = QPixmap::fromImage(*imgPtr);
    if (pixmap.isNull())
    {
        return AC_ERR;
    }

    // 5. 使用匿名图像项 - 不再使用成员变量
    QGraphicsPixmapItem* tempItem = new QGraphicsPixmapItem(pixmap);

    // 6. 安全添加图像项
    m_imageDisplaySafe = false; // 开始临界区
    m_scene_Camera->clear();    // 清除旧项
    m_scene_Camera->addItem(tempItem);
    ui->imagegraphicsView->fitInView(tempItem, Qt::KeepAspectRatio);
    m_imageDisplaySafe = true;  // 结束临界区

    // 7. 立即更新视图
    ui->imagegraphicsView->viewport()->update();

    return AC_OK;
}
void MainWindow::onSelectImageButtonClicked()
{
    // 选择图像文件
    QString file_path = QFileDialog::getOpenFileName(
        this,
        "选择图像文件",
        QDir::homePath(),
        "图像文件 (*.jpg *.jpeg *.png *.bmp *.tiff *.tif)");

    if (file_path.isEmpty())
        return;

    try
    {
        // 加载图像
        cv::Mat loadedImage = cv::imread(file_path.toStdString(), cv::IMREAD_COLOR);
        if (loadedImage.empty())
        {
            ShowLog(tr("无法加载图像文件：%1").arg(file_path), log_color_red);
            return;
        }

        // 更新当前图像
        current_image_ = loadedImage.clone(); // 确保独立副本

        // 显示原始图像
        displayImage(current_image_, QString("已加载：%1").arg(QFileInfo(file_path).fileName()));

        // 更新状态栏
        statusBar()->showMessage(QString("已加载图像：%1 (%2 x %3)")
                                     .arg(QFileInfo(file_path).fileName())
                                     .arg(current_image_.cols)
                                     .arg(current_image_.rows),
                                 20);
        Displayimg = true;
    }
    catch (const cv::Exception &e)
    {
        ShowLog(tr("OpenCV错误：%1").arg(e.what()), log_color_red);
        qDebug() << "OpenCV exception:" << e.what();
    }
    catch (const std::exception &e)
    {
        ShowLog(tr("错误：%1").arg(e.what()), log_color_red);
        qDebug() << "Exception:" << e.what();
    }
}

int MainWindow::InitCamerar()
{
    if (m_camerar != nullptr)
    {
        ShowLog("InitCamerar:" + tr("已经存在"));
        return AC_OK;
    }

    m_camerar = new Camerar;
    if (m_camerar == nullptr)
    {
        ShowLog(tr("相机初始化失败：内存不足"), log_color_red);
        return AC_ERR;
    }

    // 初始化相机场景
    // 如果之前有场景，先清理旧的 pixmapItem
    if (pixmapItem) {
        pixmapItem = nullptr;  // QPointer 会自动处理，但显式重置更安全
    }

    m_scene_Camera = new QGraphicsScene(this);
    // m_scene_Camera2 = new QGraphicsScene(this);
    if (ui && ui->imagegraphicsView)
    {
        ui->imagegraphicsView->setScene(m_scene_Camera);
        ui->imagegraphicsView->setRenderHint(QPainter::Antialiasing);
    }

    connect(m_camerar, &Camerar::ShowLog, this, &MainWindow::ShowLog);
    // imageReady 信号用于单帧采集（CollectImg），直接调用 DisplayImg
    connect(m_camerar, &Camerar::imageReady, this, [this](const QImage&) {
        DisplayImg();
    });
    // 连续模式和触发模式的图像信号
    connect(m_camerar, &Camerar::SendContinousImg, this, &MainWindow::GetContinousImg);
    connect(m_camerar, &Camerar::CamerarImage, this, &MainWindow::HardTriggerImg);
    if (!m_camerar->isCameraThreadInit())
    {
        ShowLog(tr("相机线程初始化失败"), log_color_red);

        if (m_camerar != nullptr)
        {
            delete m_camerar;
            m_camerar = nullptr;
        }

        return AC_ERR;
    }

    m_paramConfigs =
        {
            {"曝光", CameraParamConfig::Float, 20, 500000, {}},
            {"增益", CameraParamConfig::Float, 0, 23.5, {}},
            {"帧率", CameraParamConfig::Float, 2, 100000, {}},
            {"宽", CameraParamConfig::Int, 32, 4024, {}},
            {"高", CameraParamConfig::Int, 4, 3036, {}},
            {"触发模式", CameraParamConfig::Enum, 0, 1, {"软触发", "硬触发"}},
            {"触发源", CameraParamConfig::Enum, 0, 25, {"外部", "内部", "软件"}},
            {"X反转", CameraParamConfig::Bool, 0, 1, {}},
            {"Y反转", CameraParamConfig::Bool, 0, 1, {}}
        };

    ShowLog(tr("相机初始化成功"), log_color_green);
    return AC_OK;
}


int MainWindow::ConnectCamera()
{
    if (m_camerar == nullptr)
    {
        ShowLog("ConnectCamera:" + tr("相机为空"), log_color_red);
        return AC_ERR;
    }

    int ret;

    ret = m_camerar->ConnectCamera();
    if (ret != AC_OK)
    {
        ShowLog(tr("连接相机失败"), log_color_red);
        return AC_ERR;
    }

    ShowLog(tr("连接相机成功"), log_color_green);
    return AC_OK;
}

void MainWindow::BtnConnectCamera_clicked()
{
    ShowLog(tr("[BtnConnectCamera_clicked]|点击操作: 连接相机"), log_color_green);
    int ret = 0;
    ret = ConnectCamera();
    if (ret != AC_OK)
    {
        ShowLog("BtnConnectCamera_clicked : " + tr("连接相机失败"), log_color_red);
        return;
    }
}


// void MainWindow::BtnContinousImg_clicked()
// {
//     ShowLog(tr("[BtnContinousImg_clicked]|点击操作: 单帧采集"), log_color_green);

//     // 如果是连续采集模式，停止它
//     if (m_camerar && m_camerar->IsThreadRunning())
//     {
//         StopCameraContinuty();
//         ShowLog("2222");
//         ShowLog(tr("已停止连续采集，切换为单帧采集"), log_color_blue);
//         ShowLog("444");
//         // 等待线程停止
//         // QElapsedTimer timer;
//         // timer.start();
//         // while (m_camerar->IsThreadRunning() && timer.elapsed() < 500)
//         // {
//         //     QThread::msleep(10);
//         // }
//     }

//     // 执行单帧采集
//     ShowLog("8888");
//     int ret = StartCameraContinuty();
//     ShowLog("999");
//     if (ret == AC_OK)
//     {
//         ShowLog(tr("单帧采集成功"), log_color_green);
//     }
//     else
//     {
//         ShowLog(tr("单帧采集失败"), log_color_red);
//     }
// }
void MainWindow::BtnContinousImg_clicked()
{

    // 连接相机
    if (!m_camerar->m_isCameraOpened || !m_camerar->m_camera)
    {
        if (ConnectCamera() != AC_OK)
        {
            ShowLog(tr("连接失败"), log_color_red);
            return;
        }
    }

    // 配置相机
    m_camerar->BMode = 0;
    if (m_camerar->SetCameraParamEnum(Camerar::TriggerMode, m_camerar->BMode) != AC_OK)
    {
        ShowLog(tr("设置失败"), log_color_red);
    }
    m_camerar->setMode(2);
    // 切换采集状态
    if (m_camerar->IsThreadRunning())
    {
        StopCameraContinuty();
        // 等待线程停止
        QElapsedTimer timer;
        timer.start();
        while (m_camerar->IsThreadRunning() && timer.elapsed() < 500)
        {
            QThread::msleep(10);
        }
        ShowLog(tr("连续采集已停止"), log_color_green);
    }
    else
    {
        if (StartCameraContinuty() == AC_OK)
        {
            ShowLog(tr("连续采集已启动"), log_color_green);
            Creame_Sign = true;
    }
}
}
void MainWindow::GetContinousImg() //槽函数 -- 实时显示
{
    // ShowLog("Mode == 22");
    if (m_camerar == nullptr)
    {
        ShowLog("StopCameraContinuty:" + tr("相机为空"), log_color_red);
        return ;
    }
    // QImage* image = m_camerar->GetImg();
    DisplayImg();
}


/// 全自动 --- 硬触发方式
void MainWindow::HardTriggerImg()
{
#ifdef SCARA_WITH_SEGMENTATION
    /// 1 ---- 调用DisplayImg进行显示
    if (m_camerar == nullptr || !ui) {
        return;
    }
    DisplayImg();

    /// 2 ---- 进行YOLO推理
    if (!m_yoloProcessor || !m_yoloProcessor->IsModelLoaded()) {
        ShowLog("错误：YOLO模型未加载", log_color_red);
        return;
    }

    // 获取相机图像
    QImage* imgPtr = m_camerar->GetImg();
    if (!imgPtr || imgPtr->isNull()) {
        return;
    }

    // 将QImage转换为cv::Mat
    cv::Mat trigger_image = QImageToCvMat(*imgPtr);
    if (trigger_image.empty()) {
        return;
    }

    // 降低输入分辨率以加快推理速度
    cv::Mat resized_image;
    double scale_factor = 0.8;
    cv::resize(trigger_image, resized_image, cv::Size(), scale_factor, scale_factor, cv::INTER_LINEAR);
    
    // 执行YOLO推理
    results.clear();
    if (!m_yoloProcessor->DetectAndSegment(resized_image, results)) {
        return;
    }

    // 将结果坐标和掩码缩放回原始图像尺寸（安全检查：避免除零）
    if (scale_factor > 1e-6) {
        for (auto& result : results) {
            // 缩放边界框坐标
            result.boundingBox.x = static_cast<int>(result.boundingBox.x / scale_factor);
            result.boundingBox.y = static_cast<int>(result.boundingBox.y / scale_factor);
            result.boundingBox.width = static_cast<int>(result.boundingBox.width / scale_factor);
            result.boundingBox.height = static_cast<int>(result.boundingBox.height / scale_factor);
            
            // 缩放掩码
            if (!result.mask.empty()) {
                cv::Mat resizedMask;
                cv::Size targetSize(trigger_image.cols, trigger_image.rows);
                cv::resize(result.mask, resizedMask, targetSize, 0, 0, cv::INTER_LINEAR);
                result.mask = resizedMask;
            }
            
            // 缩放旋转矩形（如果存在）
            if (result.rotRect.size.width > 0 && result.rotRect.size.height > 0) {
                result.rotRect.center.x /= scale_factor;
                result.rotRect.center.y /= scale_factor;
                result.rotRect.size.width /= scale_factor;
                result.rotRect.size.height /= scale_factor;
            }
        }
    }

    // 绘制检测结果并显示
    cv::Mat result_image = trigger_image.clone();
    m_yoloProcessor->DrawSegmentResults(result_image, results);
    displayImage(result_image, QString("硬触发检测 - %1 个目标").arg(results.size()));

    /// 3 ---- 筛选特定类别并存储中心坐标到数组
    m_detectedRobotCoords.clear();
    m_detectedRobotCoords.reserve(results.size());
    m_detectedAngles.clear();
    m_detectedAngles.reserve(results.size());

    if (!m_px2rb.valid) {
        ShowLog("警告：像素到机械坐标映射未标定", log_color_red);
        return;
    }

    for (const auto &result : results)
    {
        if (result.className == "DEG_BLACK" || result.className == "DEG_BLUE" || 
            result.className == "DEG_W1" || result.className == "DEG_W2")
        {
            if (result.boundingBox.width > 0 && result.boundingBox.height > 0)
            {
                int centerX = result.boundingBox.x + result.boundingBox.width / 2;
                int centerY = result.boundingBox.y + result.boundingBox.height / 2;
                QPointF pixelCenter(centerX, centerY);
                QPointF robotCoord = m_px2rb.map(pixelCenter);
                m_detectedRobotCoords.push_back(robotCoord);
                m_detectedAngles.push_back(result.angle);  // 存储对应的角度
            }
        }
    }

    if (m_detectedRobotCoords.empty())
    {
        return;
    }

    ShowLog(QString("硬触发检测完成：检测到 %1 个目标点").arg(m_detectedRobotCoords.size()), log_color_green);

    // /// 4 ---- 将坐标数组转换为waypoints并进行逆运动学计算
    // 获取机器人参数
    double L1 = ui->L1Value->value();
    double L2 = ui->L2Value->value();
    const double deg2rad = M_PI / 180.0;
    double predictedAngle = m_predictedAngleDeg;
    double predictedAltitude = m_predictedAltitude;
    double J1 = ui->J1Angle->value() - predictedAngle;
    double J2 = ui->J2Angle->value() - predictedAngle;

    // 若限位角度太小，则默认使用 ±180°
    double J1Eff = (std::abs(J1) > 0.1) ? J1 : 180.0;
    double J2Eff = (std::abs(J2) > 0.1) ? J2 : 180.0;

    double t1_min = -J1Eff * deg2rad;
    double t1_max = J1Eff * deg2rad;
    double t2_min = -J2Eff * deg2rad;
    double t2_max = J2Eff * deg2rad;

    robot->SetAngel(t1_min, t1_max, t2_min, t2_max, 0.0349, M_PI / 2);

    // 转换为 Point2D waypoints
    std::vector<Point2D> waypoints;
    waypoints.reserve(m_detectedRobotCoords.size());

    const double sumL = L1 + L2;
    const double diffL = std::abs(L1 - L2);

    for (const auto &coord : m_detectedRobotCoords)
    {
        double x = coord.x();
        double y = coord.y();
        double r = std::hypot(x, y);

        // 投影到可达工作空间
        if (r > sumL + 1e-6 || r < diffL - 1e-6)
        {
            double targetR = std::clamp(r, diffL, sumL);
            double scale = (r > 1e-9) ? (targetR / r) : 0.0;
            double nx = x * scale;
            double ny = y * scale;
            waypoints.emplace_back(nx, ny);
        }
        else
        {
            waypoints.emplace_back(x, y);
        }
    }

    // 检查矩形限制
    if (m_hasRectLimit && !areWaypointsWithinCurrentLimit(waypoints))
    {
        ShowLog("硬触发：检测点超出当前安全限制", log_color_red);
        return;
    }

    /// 5 ---- 设置ModeCheck为1（批量模式）并保存配置
    if (ui->ModeCheck != nullptr)
    {
        ui->ModeCheck->setCurrentIndex(1);
        m_modeCheck = 1;
        BtnModeCheck_Clicked();
    }

    /// 5.5 ---- 在PointgraphicsView上绘制检测到的点（紫色路径）
    if (!m_detectedRobotCoords.empty() && m_tablescene)
    {
        // 清除之前的硬触发轨迹
        auto removeLineItem = [](QGraphicsLineItem *line)
        {
            if (!line) return;
            if (line->scene())
            {
                line->scene()->removeItem(line);
            }
            delete line;
        };
        for (QGraphicsLineItem *line : m_hardTriggerTrajectoryLines)
        {
            removeLineItem(line);
        }
        m_hardTriggerTrajectoryLines.clear();

        auto removeEllipseItem = [](QGraphicsEllipseItem *item)
        {
            if (!item) return;
            if (item->scene())
            {
                item->scene()->removeItem(item);
            }
            delete item;
        };
        for (QGraphicsEllipseItem *point : m_hardTriggerTrajectoryPoints)
        {
            removeEllipseItem(point);
        }
        m_hardTriggerTrajectoryPoints.clear();

        // 绘制新的硬触发轨迹（紫色）
        QPen magentaPen(Qt::magenta);
        magentaPen.setWidthF(3.5);
        QBrush magentaBrush(Qt::magenta);

        const qreal pointRadius = 2.5;
        const qreal highZValue = 100; // 与规划轨迹相同的层级

        // 绘制轨迹点和连线
        QPointF prevPoint;
        bool hasPrevPoint = false;

        for (const QPointF &coord : m_detectedRobotCoords)
        {
            // 绘制点
            QGraphicsEllipseItem *pointItem = m_tablescene->addEllipse(
                coord.x() - pointRadius,
                coord.y() - pointRadius,
                2 * pointRadius,
                2 * pointRadius,
                magentaPen,
                magentaBrush);
            if (pointItem)
            {
                pointItem->setZValue(highZValue);
                m_hardTriggerTrajectoryPoints.append(pointItem);
            }

            // 绘制连线
            if (hasPrevPoint)
            {
                QGraphicsLineItem *lineItem = m_tablescene->addLine(
                    QLineF(prevPoint, coord),
                    magentaPen);
                if (lineItem)
                {
                    lineItem->setZValue(highZValue - 1);
                    m_hardTriggerTrajectoryLines.append(lineItem);
                }
            }

            prevPoint = coord;
            hasPrevPoint = true;
        }

        ShowLog(QString("已绘制 %1 个硬触发检测点（紫色）").arg(m_detectedRobotCoords.size()), log_color_green);
    }

    /// 6 ---- 使用worldToJointBatch进行逆运动学计算
    std::optional<std::vector<JointState>> traj = robot->worldToJointBatch(waypoints);
    
    if (!traj)
    {
        ShowLog("硬触发：逆运动学计算失败", log_color_red);
        return;
    }

    ShowLog(QString("硬触发：逆运动学计算成功，共 %1 个轨迹点").arg(traj->size()), log_color_green);

    /// 7 ---- 转换为世界坐标点并批量发送
    std::vector<QPointF> trajectoryWorldPoints;
    trajectoryWorldPoints.reserve(traj->size());
    
    for (size_t j = 0; j < traj->size(); ++j)
    {
        const auto &js = (*traj)[j];
        auto positions = robot->forwardKinematics(js.theta1, js.theta2);
        const auto &end_effector = positions[1];
        trajectoryWorldPoints.emplace_back(end_effector.x, end_effector.y);
    }

    // 批量发送轨迹
    // 注意：sendTrajectoryToHost 函数内部会自动处理关节3和关节4：
    // - 关节3：使用 ui->Z_height->value() 的值
    // - 关节4：如果m_detectedAngles有效则使用检测到的角度，否则使用默认值0
    // 第一个点直接使用 Z_height 和对应的角度，后续点通过 TrajectorySender 使用已设置的值
    std::vector<float> j4AnglesToSend;
    if (m_detectedAngles.size() == waypoints.size())
    {
        // 角度数组大小与waypoints一致，可以直接使用
        j4AnglesToSend = m_detectedAngles;
        sendTrajectoryToHost(*traj, trajectoryWorldPoints, j4AnglesToSend);
        ShowLog(QString("硬触发：已发送 %1 个轨迹点到主机（关节3=Z_height=%2, 关节4=使用检测角度）")
                .arg(traj->size())
                .arg(ui->Z_height->value()),
                log_color_green);
    }
    else
    {
        // 角度数组大小不匹配，使用默认值0
        sendTrajectoryToHost(*traj, trajectoryWorldPoints);
        ShowLog(QString("硬触发：已发送 %1 个轨迹点到主机（关节3=Z_height=%2, 关节4=0，角度数组大小不匹配）")
                .arg(traj->size())
                .arg(ui->Z_height->value()),
                log_color_green);
    }
#else
    if (m_camerar && ui) DisplayImg();
    ShowLog(tr("硬触发图像已接收，实例分割模块未启用。"), log_color_red);

#endif
}
int MainWindow::StartCameraContinuty()
{
    ShowLog(tr("1111"));
    ShowLog(tr("开始连续采集"));
    if (m_camerar == nullptr)
    {
        ShowLog("StartCameraContinuty:" + tr("相机为空"), log_color_red);
        return AC_ERR;
    }

    int ret;
    ret = m_camerar->StartContinous();
        if (ret != AC_OK)
        {
        ShowLog(tr("开启连续采集失败"), log_color_red);
            return AC_ERR;
        }
    // QImage* image = m_camerar->GetImg();
    DisplayImg();
    ui->BtnContinousImg->setText(tr("停止采集"));
    m_cameraSign = true;
    return AC_OK;
    }

int MainWindow::StopCameraContinuty()
    {
    ShowLog(tr("停止连续采集"));
    if (m_camerar == nullptr)
    {
        ShowLog("StopCameraContinuty:" + tr("相机为空"), log_color_red);
        return AC_ERR;
    }

    int ret;

    ret = m_camerar->StopContinous();
    if (ret != AC_OK)
    {
        ShowLog(tr("关闭连续采集失败"), log_color_red);
        return AC_ERR;
    }

    ui->BtnContinousImg->setText(tr("连续采集"));
    m_cameraSign = false;
    return AC_OK;
}


void MainWindow::dumpCameraState()
{
    if (m_camerar == nullptr)
    {
        ShowLog(tr("相机对象为空"), log_color_red);
        return;
    }

    QString stateInfo = QString("相机状态:\n")
                        + QString("  初始化: %1\n").arg(m_cameraInitialized)
                        + QString("  相机指针: %1\n").arg(m_camerar->m_camera != nullptr ? "有效" : "空")
                        + QString("  相机打开: %1\n").arg(m_camerar->m_isCameraOpened)
                        + QString("  线程运行: %1\n").arg(m_camerar->IsThreadRunning());

    ShowLog(stateInfo, log_color_blue);
}


cv::Mat MainWindow::QImageToCvMat(const QImage &image)
{
    cv::Mat mat;

    switch (image.format())
    {
    case QImage::Format_ARGB32:
    case QImage::Format_RGB32:
    case QImage::Format_ARGB32_Premultiplied:
        mat = cv::Mat(image.height(), image.width(), CV_8UC4,
                      const_cast<uchar*>(image.bits()),
                      static_cast<size_t>(image.bytesPerLine()));
        break;
    case QImage::Format_RGB888:
        mat = cv::Mat(image.height(), image.width(), CV_8UC3,
                      const_cast<uchar*>(image.bits()),
                      static_cast<size_t>(image.bytesPerLine()));
        cv::cvtColor(mat, mat, cv::COLOR_RGB2BGR);
        break;
    case QImage::Format_Grayscale8:
        mat = cv::Mat(image.height(), image.width(), CV_8UC1,
                      const_cast<uchar*>(image.bits()),
                      static_cast<size_t>(image.bytesPerLine()));
        // 将灰度图转换为三通道（如果YOLO模型需要三通道输入）
        cv::cvtColor(mat, mat, cv::COLOR_GRAY2BGR);
        break;
    case QImage::Format_Indexed8:
        mat = cv::Mat(image.height(), image.width(), CV_8UC1,
                      const_cast<uchar*>(image.bits()),
                      static_cast<size_t>(image.bytesPerLine()));
        // 将索引图转换为三通道（如果YOLO模型需要三通道输入）
        cv::cvtColor(mat, mat, cv::COLOR_GRAY2BGR);
        break;
    default:
        // 其他格式尝试转换为RGB格式
        QImage converted = image.convertToFormat(QImage::Format_RGB888);
        mat = cv::Mat(converted.height(), converted.width(), CV_8UC3,
                      const_cast<uchar*>(converted.bits()),
                      static_cast<size_t>(converted.bytesPerLine()));
        cv::cvtColor(mat, mat, cv::COLOR_RGB2BGR);
        break;
    }

    return mat.clone(); // 返回深拷贝，避免共享数据
}

QImage MainWindow::cvMatToQImage(const cv::Mat &mat)
{
    if (mat.empty())
    {
        return QImage();
    }

    try
    {
        if (mat.channels() == 3)
        {
            // BGR转RGB
            cv::Mat rgb;
            cv::cvtColor(mat, rgb, cv::COLOR_BGR2RGB);

            // 确保数据连续
            if (!rgb.isContinuous())
            {
                rgb = rgb.clone();
            }

            QImage qimage((const uchar*)rgb.data, rgb.cols, rgb.rows,
                          static_cast<int>(rgb.step), QImage::Format_RGB888);
            return qimage.copy(); // 必须复制数据
        }
        else if (mat.channels() == 1)
        {
            // 灰度图像
            cv::Mat tempImage = mat;
            if (!tempImage.isContinuous())
            {
                tempImage = tempImage.clone();
            }

            QImage qimage((const uchar*)tempImage.data, tempImage.cols, tempImage.rows,
                          static_cast<int>(tempImage.step), QImage::Format_Grayscale8);
            return qimage.copy();
        }
        else if (mat.channels() == 4)
        {
            // RGBA图像
            cv::Mat rgba;
            cv::cvtColor(mat, rgba, cv::COLOR_BGRA2RGBA);

            if (!rgba.isContinuous())
            {
                rgba = rgba.clone();
            }

            QImage qimage((const uchar*)rgba.data, rgba.cols, rgba.rows,
                          static_cast<int>(rgba.step), QImage::Format_RGBA8888);
            return qimage.copy();
        }
        else
        {
            qDebug() << "不支持的图像格式，通道数:" << mat.channels();
            return QImage();
        }
    }
    catch (const cv::Exception& e)
    {
        qDebug() << "cvMatToQImage: OpenCV异常:" << e.what();
        return QImage();
    }
    catch (const std::exception& e)
    {
        qDebug() << "cvMatToQImage: 异常:" << e.what();
        return QImage();
    }
}


/**
 * @brief 九点标定测试按钮点击事件
 */
// void MainWindow::onNineCalibrationTestClicked()
// {
//     ShowLog("开始九点标定", log_color_green);

//     if (current_image_.empty())
//     {
//         // 如果没有当前图像，提示用户先选择图像
//         ShowLog("请先选择或拍摄九点标定图片", log_color_red);

//         // 尝试使用相机图像（如果已连接）
//         if (m_camerar != nullptr)
//         {
//             QImage* imgPtr = m_camerar->GetImg();
//             if (imgPtr && !imgPtr->isNull())
//             {
//                 // 将QImage转换为cv::Mat
//                 current_image_ = QImageToCvMat(*imgPtr);
//                 ShowLog(tr("使用相机拍摄的图像进行九点标定"), log_color_green);
//             }
//             else
//             {
//                 ShowLog("请先使用相机拍摄图像或选择本地图像", log_color_red);
//                 return;
//             }
//         }
//         else
//         {
//             // 可以自动触发选择图片按钮
//             QTimer::singleShot(100, this, [this](){
//                 onSelectImageButtonClicked();
//             });
//             return;
//         }
//     }

//     // 将cv::Mat转换为QImage
//     QImage qimage = cvMatToQImage(current_image_);
//     if (qimage.isNull())
//     {
//         ShowLog("图像转换失败", log_color_red);
//         return;
//     }

//     // 设置图像到Visionner
//     m_visionner->setImage(qimage);

//     // 检查是否有之前的圆心坐标
//     if (m_visionner->hasNinePoints())
//     {
//         QMessageBox::StandardButton reply;
//         reply = QMessageBox::question(this, "已有九点标定数据",
//                                       "已经存在九点标定数据，是否重新检测？",
//                                       QMessageBox::Yes | QMessageBox::No);
//         if (reply == QMessageBox::No)
//         {
//             // 显示现有数据
//             QVector<QPointF> centers = m_visionner->getCircleCenters();
//             ShowLog(QString("已有 %1 个标定点").arg(centers.size()), log_color_blue);
//             for (int i = 0; i < centers.size(); ++i)
//             {
//                 ShowLog(QString("点 %1: (%2, %3)")
//                             .arg(i + 1)
//                             .arg(centers[i].x(), 0, 'f', 3)
//                             .arg(centers[i].y(), 0, 'f', 3),
//                         log_color_blue);
//             }

//             // 显示上次处理的结果图像
//             cv::Mat processedImage = m_visionner->getProcessedImage();
//             if (!processedImage.empty())
//             {
//                 displayImage(processedImage, "上次九点标定结果");
//             }
//             return;
//         }
//         else
//         {
//             // 清除已有的数据
//             m_visionner->clearCircleCenters();
//         }
//     }

//     // 执行九点标定
//     ShowLog("正在检测圆形并计算九点标定坐标", log_color_green);

//     // 设置等待光标
//     QApplication::setOverrideCursor(Qt::WaitCursor);

//     // 执行标定
//     int result = m_visionner->ProcNineAuto();

//     // 恢复光标
//     QApplication::restoreOverrideCursor();

//     if (result == AC_OK)
//     {
//         ShowLog("九点标定完成", log_color_green);

//         // 显示检测到的圆心坐标
//         QVector<QPointF> centers = m_visionner->getCircleCenters();
//         ShowLog(QString("成功检测到 %1 个圆心坐标").arg(centers.size()), log_color_green);

//         // 显示每个点的详细信息
//         for (int i = 0; i < centers.size(); ++i)
//         {
//             ShowLog(QString("标定点 %1: X=%2, Y=%3")
//                         .arg(i + 1)
//                         .arg(centers[i].x(), 0, 'f', 3)
//                         .arg(centers[i].y(), 0, 'f', 3),
//                     log_color_green);
//         }

//         // 获取Visionner处理后的图像并显示
//         cv::Mat processedImage = m_visionner->getProcessedImage();
//         if (!processedImage.empty())
//         {
//             // 显示Visionner处理后的图像
//             displayImage(processedImage, QString("九点标定结果 - 检测到 %1 个圆形").arg(centers.size()));
//             ShowLog(QString("已显示九点标定结果图像，检测到 %1 个圆形").arg(centers.size()), log_color_green);
//         }
//         else
//         {
//             ShowLog("无法获取处理后的图像，显示原始图像", log_color_red);
//             displayImage(current_image_, "九点标定原始图像");
//         }

//         // 保存坐标文件
//         if (m_visionner->saveToFile()) {
//             ShowLog("九点标定坐标已保存到文件", log_color_green);
//         } else {
//             ShowLog("保存坐标文件失败", log_color_red);
//         }
//     }
//     else
//     {
//         ShowLog("九点标定失败，请检查图像是否包含9个清晰的圆形", log_color_red);

//         // 即使失败，也尝试显示Visionner处理后的图像（如果有）
//         cv::Mat processedImage = m_visionner->getProcessedImage();
//         if (!processedImage.empty())
//         {
//             // 显示Visionner处理后的图像
//             displayImage(processedImage, QString("九点标定结果 - 检测到 %1 个圆形（需要9个）").arg(m_visionner->getCircleCenters().size()));
//         }
//         else
//         {
//             // 显示原始图像
//             displayImage(current_image_, "九点标定原始图像");
//         }

//         QVector<QPointF> centers = m_visionner->getCircleCenters();
//         ShowLog(QString("只检测到 %1 个圆形，需要9个圆形才能完成标定").arg(centers.size()), log_color_red);
//     }
// }
void MainWindow::onNineCalibrationTestClicked()
{
    ShowLog("开始九点标定", log_color_green);


        // ... 图像检查逻辑保持不变 ...
        // 尝试使用相机图像
        if (m_camerar != nullptr)
        {
            ShowLog("SSSS",log_color_green);
            QImage* imgPtr = m_camerar->GetImg();
            if (imgPtr && !imgPtr->isNull())
            {
                current_image_ = QImageToCvMat(*imgPtr);
                ShowLog(tr("使用相机拍摄的图像进行九点标定"), log_color_green);
            }
            else
            {
                ShowLog("请先使用相机拍摄图像或选择本地图像", log_color_red);
                return;
            }
        }
        else
        {
            ShowLog("请先选择或拍摄九点标定图片", log_color_red);
            return;
        }

    // 将cv::Mat转换为QImage
    QImage qimage = cvMatToQImage(current_image_);
    if (qimage.isNull())
    {
        ShowLog("图像转换失败", log_color_red);
        return;
    }

    // 设置图像到Visionner
    m_visionner->setImage(qimage);

    // 检查是否有之前的圆心坐标
    if (m_visionner->hasNinePoints())
    {
        QMessageBox::StandardButton reply;
        reply = QMessageBox::question(this, "已有九点标定数据",
                                      "已经存在九点标定数据，是否重新检测？",
                                      QMessageBox::Yes | QMessageBox::No);
        if (reply == QMessageBox::No)
        {
            // 使用现有的数据
            processExistingNinePoints();
            return;
        }
        else
        {
            // 清除已有的数据
            m_visionner->clearCircleCenters();
        }
    }

    // 执行九点标定
    ShowLog("正在检测圆形并计算九点标定坐标", log_color_green);

    // 设置等待光标
    QApplication::setOverrideCursor(Qt::WaitCursor);

    // 执行标定
    int result = m_visionner->ProcNineAuto();

    // 恢复光标
    QApplication::restoreOverrideCursor();

    if (result == 0)  // AC_OK是0
    {
        ShowLog("九点标定完成", log_color_green);

        // 直接处理标定结果，不使用信号
        processNinePointCalibrationResult();
    }
    else
    {
        ShowLog("九点标定失败，请检查图像是否包含9个清晰的圆形", log_color_red);

        // 显示处理后的图像（如果有）
        cv::Mat processedImage = m_visionner->getProcessedImage();
        if (!processedImage.empty())
        {
            displayImage(processedImage, QString("九点标定结果 - 检测到 %1 个圆形（需要9个）").arg(m_visionner->getCircleCenters().size()));
        }
        else
        {
            displayImage(current_image_, "九点标定原始图像");
        }
    }
}


void MainWindow::processExistingNinePoints()
{
    QVector<QPointF> centers = m_visionner->getCircleCenters();
    ShowLog(QString("使用已有的 %1 个标定点").arg(centers.size()), log_color_blue);

    for (int i = 0; i < centers.size(); ++i)
    {
        ShowLog(QString("点 %1: (%2, %3)")
                    .arg(i + 1)
                    .arg(centers[i].x(), 0, 'f', 3)
                    .arg(centers[i].y(), 0, 'f', 3),
                log_color_blue);
    }

    // 显示上次处理的结果图像
    cv::Mat processedImage = m_visionner->getProcessedImage();
    if (!processedImage.empty())
    {
        displayImage(processedImage, "上次九点标定结果");
    }

    // 直接调用处理九点标定结果的函数
    processNinePointCalibrationResult();
}

void MainWindow::processNinePointCalibrationResult()
{
    // 从Visionner获取圆心坐标
    QVector<QPointF> centers = m_visionner->getCircleCenters();

    if (centers.size() < 9)
    {
        ShowLog(QString("只检测到 %1 个圆形，需要9个圆形才能完成标定").arg(centers.size()), log_color_red);
        return;
    }

    m_ninePixelPts = centers;

    ShowLog(QString("成功检测到 %1 个圆心坐标").arg(centers.size()), log_color_green);
    for (int i = 0; i < centers.size(); ++i)
    {
        ShowLog(QString("标定点 %1: X=%2, Y=%3")
                    .arg(i + 1)
                    .arg(centers[i].x(), 0, 'f', 3)
                    .arg(centers[i].y(), 0, 'f', 3),
                log_color_green);
    }

    cv::Mat processedImage = m_visionner->getProcessedImage();
    if (!processedImage.empty())
    {
        displayImage(processedImage, QString("九点标定结果 - 检测到 %1 个圆形").arg(centers.size()));
        ShowLog(QString("已显示九点标定结果图像，检测到 %1 个圆形").arg(centers.size()), log_color_green);
    }
    else
    {
        ShowLog("无法获取处理后的图像，显示原始图像", log_color_red);
        displayImage(current_image_, "九点标定原始图像");
    }

    if (m_visionner->saveToFile())
    {
        ShowLog("九点标定坐标已保存到文件", log_color_green);
    }
    else
    {
        ShowLog("保存坐标文件失败", log_color_red);
    }

    // 建立像素到机器的映射
    tryBuildMappingIfReady();
}

/**
 * @brief Visionner处理完成信号处理
 */
void MainWindow::onVisionnerProcessingCompleted(bool success, const QString& message)
{
    if (success) {
        ShowLog(QString("Visionner处理完成: %1").arg(message), log_color_green);
    } else {
        ShowLog(QString("Visionner处理失败: %1").arg(message), log_color_red);
    }
}


/**
 * @brief Visionner圆心检测信号处理
 */
void MainWindow::onVisionnerCircleDetected(const QPointF& center, int index)
{
    ShowLog(QString("检测到圆心 %1: X=%2, Y=%3")
                .arg(index + 1)
                .arg(center.x(), 0, 'f', 3)
                .arg(center.y(), 0, 'f', 3),
            log_color_blue);
}

void MainWindow::on_btnRecordCoord_clicked()
{
    if (!m_hasLastRealtimePoint)
    {
        ShowLog("暂无世界坐标可记录，请先运行机械臂", log_color_red);
        return;
    }

    if (m_nineRobotPts.size() >= 9)
    {
        ShowLog("已记录9个机械坐标，如需重新记录请先清空", log_color_red);
        return;
    }

    const QPointF p = m_lastRealtimePoint;
    m_nineRobotPts.append(p);

    ShowLog(QString("记录机械坐标[%1/9]: X=%2 mm, Y=%3 mm")
                .arg(m_nineRobotPts.size())
                .arg(p.x(), 0, 'f', 6)
                .arg(p.y(), 0, 'f', 6),
            log_color_green);

    tryBuildMappingIfReady();
}

void MainWindow::on_btnClearNine_clicked()
{
    m_nineRobotPts.clear();
    m_ninePixelPts.clear();
    m_px2rb.valid = false;

    ShowLog("已清空九点机械/像素数据与映射", log_color_blue);
}

void MainWindow::onNinePixelPointsReady(const QVector<QPointF>& pts)
{
    ShowLog("onNinePixelPointsReadyonNinePixelPointsReady", log_color_green); //没有触发
    if (pts.size() != 9)
    {
        ShowLog(QString("收到像素点数量=%1，不是9，已忽略").arg(pts.size()), log_color_red);
        return;
    }

    m_ninePixelPts = pts;

    ShowLog("已接收九点像素圆心坐标", log_color_green);
    for (int i = 0; i < m_ninePixelPts.size(); ++i)
    {
        const QPointF& p = m_ninePixelPts[i];
        ShowLog(QString("像素点[%1]: u=%2, v=%3")
                    .arg(i+1)
                    .arg(p.x(), 0, 'f', 6)
                    .arg(p.y(), 0, 'f', 6),
                log_color_blue);
    }

    tryBuildMappingIfReady();
}


void MainWindow::tryBuildMappingIfReady()
{
    if (m_nineRobotPts.size() != 9) return;
    if (m_ninePixelPts.size() != 9) return;

    // 一定要保证 像素点顺序 和 机械点顺序 一一对应
    // 手动记录时，必须按同样的顺序移动机械臂
    QString fitMsg;
    m_px2rb = PixelToRobotMapper::fitAffineLeastSquares(m_ninePixelPts, m_nineRobotPts, &fitMsg);

    if (!m_px2rb.valid)
    {
        ShowLog("映射计算失败：" + fitMsg, log_color_red);
        return;
    }

    ShowLog("映射计算成功：" + fitMsg, log_color_green);

    // 保存到工作路径（应用程序目录）
    QString execDir = QCoreApplication::applicationDirPath();
    QDir appDir(execDir);
    QString filePath = appDir.filePath("CameraParam/PixelCoord/pixel_to_robot.yaml");

    // 确保目录存在
    QFileInfo fileInfo(filePath);
    QDir dir = fileInfo.absoluteDir();
    if (!dir.exists())
    {
        if (!dir.mkpath("."))
        {
            ShowLog(tr("无法创建目录: %1").arg(dir.absolutePath()), log_color_red);
            return;
        }
    }

    QString saveMsg;
    const bool ok = PixelToRobotMapper::saveAffineToYaml(filePath, m_px2rb, &saveMsg);
    if (ok)
    {
        ShowLog("映射已保存: " + filePath, log_color_green);
    }
    else
    {
        ShowLog("映射保存失败: " + saveMsg, log_color_red);
    }
}

void MainWindow::on_btnCalcMapping_clicked()
{
    // 手动触发
    if (m_nineRobotPts.size() != 9 || m_ninePixelPts.size() != 9)
    {
        ShowLog(QString("数据不足：机械点=%1/9，像素点=%2/9")
                    .arg(m_nineRobotPts.size())
                    .arg(m_ninePixelPts.size()),
                log_color_red);
        return;
    }
    tryBuildMappingIfReady();
}


