#ifndef MAINWINDOW_H
#define MAINWINDOW_H
#include "public_macro.h"
#include <QMainWindow>
#include <QVector>
#include <QPointF>
#include <QMouseEvent>
#include <vector>
#include "NumberKeyboardDialog.h"
#include "communicator.h"
#include "carshhandler.h"
#include <QGraphicsEllipseItem>
#include <QGraphicsPixmapItem>
#include <QRectF>
#include <QPointer>
#include <QSet>
#include <vector>
#include <QCheckBox>
#include <opencv2/opencv.hpp>
#include "yolo_onnx.h"
#include "camerar.h"
#ifdef SCARA_WITH_SEGMENTATION
#include "YOLOSegmentORT.h"
#endif
#include "scara_robot_enhanced.h"
#include "VisualCaculate.h"
#include <QFutureWatcher>
#include "visionner.h"
#include "PixelToRobotMapper.h"


class QGraphicsTextItem;
class QGraphicsPathItem;
class CommunicationThread;
class TrajectorySender;

Q_DECLARE_METATYPE(Log_color)
QT_BEGIN_NAMESPACE
namespace Ui
{
    class MainWindow;
}
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
Q_OBJECT

public:
/**
 * ==============================    public Function   =====================================
 */
MainWindow(QWidget *parent = nullptr);
~MainWindow();
/**
 * @brief System_Config
 * @details 保存系统Config设置
 */
void System_Config();
/**
 * @brief Draw_Grid
 * @details 背景网格设置
 */
void Draw_Grid();
/**
 * @brief ShowLogList
 * @details 批量显示通信数据
 * @param Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU  通信格式
 */
void ShowLogList(QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> Msg);
/**
 * @brief ShowLog
 * @details 打印信息显示
 * @param msg 消息
 * @param color 颜色
 */
void ShowLog(QString msg, Log_color color = log_color_green);
/**
 * @brief DeleteShowLog
 * @details 清空消息打印
 */
void DeleteShowLog();
/**
 * @brief BtnPathend_Clicked
 * @details 结束直线规划 -- 打印点位世界坐标
 */
void BtnPathend_Clicked();
/**
 * @brief InitRobot
 * @details 初始化机器人robot 并进行signals通信
 */
void InitRobot();
/**
 * @brief PoseToJoints_Clicked
 * @details 机器人逆解分析
 * @details 发送模式 : 取料 --> 逆解  随动 --> 插值(初始位姿+结束位姿直线判断)
 */
void PoseToJoints_Clicked();
/**
 * @brief PointClear_Clicked
 * @details 清空点位，重新绘制背景网格、数轴、特别是基于有限角度的工作区间
 */
void PointClear_Clicked();
/**
 * @brief ClearPos_Clicked
 * @details 清空轨迹，直接调用clearRealtimeTrajectory 清空实时轨迹保留最后一个点
 */
void ClearPos_Clicked();
/**
 * @brief BtnModeCheck_Clicked
 * @details 发送模式选择  --- 选择发送模式并保存相关模式至系统设置
 */
void BtnModeCheck_Clicked();
/**
 * @brief Jrke_Clicked
 * @details 安全检测  --- 生成矩形限制用于后续定制框架上面
 */
void Jrke_Clicked();
/**
 * @brief DeleteJrke_Clicked
 * @details 安全检测取消
 */
void DeleteJrke_Clicked();
/**
 * @brief Reduce_Clicked
 * @details 缩小 -- 代替鼠标滚轮
 */
void Reduce_Clicked();
/**
 * @brief BthCameraConfig_clicked
 * @details 修改参数 -- 修改相机参数
 */
void BthCameraConfig_clicked();

/**
 * @brief BthBlock_clicked
 * @details 屏蔽函数 -- 屏蔽圆形区域
 */
void BthBlock_clicked();
/**
 * @brief BthDeleteBlock_clicked
 * @details 屏蔽函数 -- 消除屏蔽圆形区域
 */
void BthDeleteBlock_clicked();
/**
 * @brief SetCameraParam
 * @details 修改参数 -- 修改参数设置
 */
int SetCameraParam();
/**
 * @brief GetPos_Clicked
 * @details 获取点位 -- 用手动获取机械手点位
 */
void GetPos_Clicked();
/**
 * @brief Enlarge_Clicked
 * @details 扩大 -- 代替鼠标滚轮
 */
void Enlarge_Clicked();
/**
 * @brief OpenPath_Clicked
 * @details 打开路径图 -- 打开路径图并进行后续计算
 */
void OpenPath_Clicked();
/**
 * @brief SavePath_Clicked
 * @details 保存路径图 -- 保存直线规划数据为Json文件
 */
void SavePath_Clicked();
/**
 * @brief BtnLineDraw_Clicked
 * @details 直线规划 -- 点击开始进行直线规划
 */
void BtnLineDraw_Clicked();
/**
 * @brief InitCommunicator
 * @details 初始化通信线程模块
 */
int InitCommunicator();
/**
 * @brief getUIValues
 * @details 获取UI数据
 * @param L1 : 关节1连杆长度
 * @param L2 : 关节2连杆长度
 * @param J1Limit : 关节1角度
 * @param J2Limit : 关节2角度
 */
void getUIValues(double &L1, double &L2, double &J1Limit, double &J2Limit);
/**
 * @brief onSceneMouseMoved
 * @details 获取鼠标数据
 * @param x : x
 * @param y : y
 */
void onSceneMouseMoved(double x, double y);
/**
 * @brief onContextDrawRequested
 * @details 右键点击Draw
 */
void onContextDrawRequested();
/**
 * @brief onContextDeleteRequested
 * @details 右键点击Delete
 */
void onContextDeleteRequested();
/**
 * @brief InitYOLO
 * @details WD -- 初始化YOLO 输入ONNX模型与Label标签
 * @param  m_yoloProcessor->SetThresholds(float conf, float nms);
 */
void InitYOLO();
/**
 * @brief DestructYOLO
 * @details WD -- 销毁YOLO对象
 */
void DestructYOLO();
/**
 * @brief YOLOModelInference
 * @details WD -- YOLO模型推理 -- 这里有一个YOLO异步监视器进行监听
 */
void YOLOModelInference();
/**
 * @brief Anglecaculate
 * @details WD --  角度计算 -- 使用obbPts计算旋转角度
 */
void Anglecaculate();

/**
 * @brief CalculateAngleFromObbPts
 * @details 从OBB四个点计算旋转角度（已废弃，角度信息已包含在SegmentResult中）
 * @param obbPts OBB的四个点
 * @return 旋转角度（度）
 */
float CalculateAngleFromObbPts(const std::array<cv::Point2f, 4>& obbPts);
/**
 * @brief SetValueBtn_clicked
 * @details 相机参数设置 --- 相机参数设置
 */
void SetValueBtn_clicked();

/**
 * ==============================    public Variable   =====================================
 */
QGraphicsScene *m_tablescene;               // PointgraphicsView 视图场景主题
int m_modeCheck = -1 ;                      // 模式选择 -- 0 --随动 1 -- 取料
ScaraRobotEnhanced *robot = nullptr;        // 机器人对象 -- 正解/逆解分析
QMutex m_cameraMutex;   // 互斥锁防止抢占资源
bool Creame_Sign = false; // 相机锁互斥
bool auto_start_flag = false; // 启动记录
bool m_cameraSign = false;  // 线程切换关键 -- 千万不要修改
void dumpCameraState();  // 打印相机状态信息

/**
 * @brief RecordLastWorldCoord
 * @details 记录最新的世界坐标（依赖实时轨迹/关节动画）
 */
void RecordLastWorldCoord();

QPointF mapPixelToRobot(const QPointF& px) const;

private slots:
/**
 * ==============================    public slots Function   =====================================
 */
 // void onYOLOPreprocessFinished();  // 已废弃，不再使用异步预处理
void onNineCalibrationTestClicked();    // 九点标定测试

private:
/**
 * ==============================    private Variable   =====================================
 */

/// -----  版本信息 -----

Ui::MainWindow *ui;
bool Send_flag = false;                                                         // 发送标志位
bool Send_flagAgain = false;                                                    // 发送重传标志位
bool m_isResending = false;                                                     // 标记是否正在重传（666），用于暂停999触发
QSettings *m_config = nullptr;                                                  // 系统保存对象 -- config

//主机限制
double m_predictedAngleDeg = 0.0;                                               // 主机传来的角度限制
double m_predictedAltitude = 0.0;                                               // 主机传来的高度限制

// 轨迹绘制相关状态
bool m_hasLastPoint = false;                                                    // 标记为上一条路径(规则下只能有一条工作路径)
QPointF m_lastScenePoint;                                                       // 上一点主要用于连线
QVector<QPointF> m_currentPathPoints;                                           // 当前路径点集合  -- Path 当前
QVector<QVector<QPointF>> m_allPaths;                                           // 历史路径集合（如需） --- 总Path
bool m_linePlanningActive = false;                                              // 直线规划状态：true=激活，false=空闲

// 网格背景数轴范围（mm）
const double kAxisXMin = -800.0;                                                // X负半轴
const double kAxisXMax = 800.0;                                                 // X正半轴
const double kAxisYMin = -800.0;                                                // Y负半轴
const double kAxisYMax = 800.0;                                                 // Y正半轴

QGraphicsTextItem *m_coordTextItem = nullptr;                                   // 浮动坐标标签
QGraphicsPathItem *m_outerArc = nullptr;                                        // 上半圆外边界
QGraphicsPathItem *m_innerArc = nullptr;                                        // 上半圆内边界
QGraphicsPathItem *m_outerCircleFrame = nullptr;                                // 圆形外框（当前未使用）

// 安全检测
QGraphicsPathItem *m_rectLimit = nullptr;                                       // 矩形限制边界
bool m_hasRectLimit = false;                                                    // 是否有矩形限制
double m_rectLimitHalfWidth = 0.0;                                              // 矩形限制半宽
double m_rectLimitHalfHeight = 0.0;                                             // 矩形限制半高
QRectF m_rectLimitBounds;                                                       // 矩形限制RECT点迹

// 工作区间
QPainterPath m_workspaceReachablePath;                                          // 最新工作区可达路径
QPainterPath m_workspaceForbiddenPath;                                          // 最新工作区奇解/不可达区域
QPainterPath m_workspaceAngleForbiddenPath;                                     // 角度限制不可达区域路径
QGraphicsPathItem *m_angleForbiddenArc = nullptr;                               // 角度限制不可达区域图形项
QPainterPath m_workspaceMaxLimitPath;                                           // 最大角度限制工作空间路径（红色圆）
QGraphicsPathItem *m_maxLimitArc = nullptr;                                     // 最大角度限制图形项（红色圆）
QGraphicsPathItem *m_leftLimitArc = nullptr;                                    // 左侧角度限制圆弧
QGraphicsPathItem *m_rightLimitArc = nullptr;                                   // 右侧角度限制圆弧
QGraphicsPathItem *m_rectLeftArc = nullptr;                                     // 矩形限制内的左侧圆弧（仅轮廓）
QGraphicsPathItem *m_rectRightArc = nullptr;                                   // 矩形限制内的右侧圆弧（仅轮廓）
QGraphicsPathItem *m_postureForbiddenArc = nullptr;                              // 由姿态解决定的红色不可达区域（填充）
QPainterPath m_postureForbiddenPath;                                            // 由姿态解决定的屏蔽区域（用于点击判定）
QGraphicsPathItem *m_rectAngleForbiddenArc = nullptr;                            // 矩形限制内的角度不可达区域（蓝色填充）
QPainterPath m_rectAngleForbiddenPath;                                           // 矩形限制内的角度不可达区域路径（用于点击判定）
QGraphicsPathItem *m_rectBottomRedForbiddenArc = nullptr;                         // 矩形底部边界的红色不可达区域（填充）
QPainterPath m_rectBottomRedForbiddenPath;                                        // 矩形底部边界的红色不可达区域路径（用于点击判定）
QGraphicsPathItem *m_rectBetweenArcsBlueArc = nullptr;                           // 蓝色圆弧与红色圆弧之间的蓝色不可达区域（填充）
QPainterPath m_rectBetweenArcsBluePath;                                          // 蓝色圆弧与红色圆弧之间的蓝色不可达区域路径（用于点击判定）

// 障碍物圆屏蔽区域
QGraphicsEllipseItem *m_blockCircle1 = nullptr;                                  // 障碍物圆1
QGraphicsEllipseItem *m_blockCircle2 = nullptr;                                  // 障碍物圆2（镜像）
QPainterPath m_blockCirclesPath;                                                 // 障碍物圆路径（用于点击判定）
bool m_hasBlockCircles = false;                                                  // 是否有障碍物圆
QPointF m_blockCircleCenter1;                                                    // 障碍物圆1圆心
QPointF m_blockCircleCenter2;                                                    // 障碍物圆2圆心
double m_blockCircleRadius = 0.0;                                                // 障碍物圆半径

// 数据通信 成员变量
Communicator *m_communicator = nullptr;                                         // 数据通信对象
CommunicationThread *m_commThread = nullptr;                                    // 通信线程
TrajectorySender *m_trajectorySender = nullptr;                                // 轨迹发送器
quint16 m_J1L = 0;                                                              // 显示NUm数据 -- 总点数 --666 --999
int PackNum = 0;                                                                // 当前已发送的点数索引
std::vector<JointState> m_pendingTrajectory;                                    // 待发送的轨迹数据
size_t m_totalTrajectoryPoints = 0;                                             // 总轨迹点数
QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> prepareJointData(const JointState& js,
                                                                      double worldX,
                                                                      double worldY,
                                                                      double J3_default,
                                                                      double J4_default);   // 组包通信发送

// 上一次已绘制的实时轨迹点，用于降采样
bool    m_hasLastRealtimePoint = false;
QPointF m_lastRealtimePoint = QPointF(0.0,600.0);
QVector<QGraphicsLineItem*> m_realtimeTrajectoryLines;                          // 实时轨迹多段线
QVector<QGraphicsEllipseItem*> m_realtimePointItems;                            // 保留用于兼容，但不再使用点迹

// 最新世界坐标缓存
bool    m_hasLastWorldCoord = false;
QPointF m_lastWorldCoord;

// 关节动画绘制项
QGraphicsPathItem* m_joint1Line = nullptr;                                      // 第一关节（L1）圆棒
QGraphicsPathItem* m_joint2Line = nullptr;                                      // 第二关节（L2）底端圆棒+顶端箭头
QGraphicsEllipseItem* m_baseJoint = nullptr;                                    // 基座关节点
QGraphicsEllipseItem* m_middleJoint = nullptr;                                  // 中间关节点
QGraphicsEllipseItem* m_endEffector = nullptr;                                  // 末端执行器
QGraphicsTextItem* m_endEffectorCoordText = nullptr;                            // 末端执行器坐标文本显示
QGraphicsLineItem* m_endEffectorXLine = nullptr;                                // 指向X轴的蓝色虚线
QGraphicsLineItem* m_endEffectorYLine = nullptr;                                // 指向Y轴的蓝色虚线
std::vector<QPointF> m_pendingWorldPoints;                                      // 世界坐标位置

// 规划轨迹绘制项（绿色，置于顶层）
QVector<QGraphicsLineItem*> m_plannedTrajectoryLines;                           // 规划的轨迹连线
QVector<QGraphicsEllipseItem*> m_plannedTrajectoryPoints;                       // 规划的轨迹点
QVector<QGraphicsLineItem*> m_hardTriggerTrajectoryLines;                      // 硬触发轨迹连线（紫色）
QVector<QGraphicsEllipseItem*> m_hardTriggerTrajectoryPoints;                   // 硬触发轨迹点（紫色）
AeaQt::NumberKeyboardDialog *m_numberKeyboardDialog = nullptr;

//自定义键盘
QPointer<QWidget> m_lastKeyboardTarget;                                         // 记录最近一次唤起键盘的输入控件
bool m_inCustomDialog = false;                                                  // 添加这个标志 -- 键盘事件
bool m_suppressKeyboardFocus = false;                                           // 阻止关闭瞬间再次弹出的节流标志
QSet<QWidget*> m_keyboardBlockedWidgets;                                        // 被屏蔽键盘的控件集合

// YOLO 推理
#ifdef SCARA_WITH_SEGMENTATION
YOLOSegmentORT* m_yoloProcessor;                                                    // YOLO分割处理器实例（支持掩码和角度）
std::vector<SegmentResult> results;                                                 // 分割检测结果（包含角度信息）
#endif
VisualCaculate* m_visualCaculate;                                                   // 视觉计算实例（保留用于其他功能）
std::vector<QPointF> m_detectedRobotCoords;                                         // 硬触发检测到的机械坐标数组（类成员保留资源）
std::vector<float> m_detectedAngles;                                                // 硬触发检测到的角度数组（与m_detectedRobotCoords一一对应）

// lys
// std::unique_ptr<YOLO_ONNX> yolo_;                                                   // YOLO模型
cv::Mat QImageToCvMat(const QImage &image);     //QImage转cv::Mat格式
QImage cvMatToQImage(const cv::Mat &mat);       // cv::Mat转QImage
cv::Mat current_image_;                                                             // 图像处理相关
float conf_threshold_ = 0.25f;                                                      // 置信度
float iou_threshold_ = 0.45f;                                                        // 非极大阈值NMS

// ---- 拍照标志位 ---
bool Displayimg = false;


//-----参数界面-----
QDoubleSpinBox *m_ConfigSpin[CameraParameters];             // 用于保存float类型的输入框
QSpinBox *m_IntSpin[CameraParameters];                      // 用于保存int类型的输入框
QCheckBox *m_BoolSpin[CameraParameters];                    // 用于保存bool类型的输入框
QComboBox *m_EnumSpin[CameraParameters];                    // 用于保存enum类型的输入框

QPushButton *m_ConfigBtn[CameraParameters];                 // 用于保存参数设置按钮
double m_Config[CameraParameters];                          // 用于保存参数的值


// 相机标定
Visionner *m_visionner = nullptr;                                                   // 九点标定
PixelToRobotAffine aff;                                                             // 仿射矩阵
QString err;
/**
 * ==============================    private Function   =====================================
 */
/**
 * @brief eventFilter
 * @details 事件监视器
 * @param  watched : 监视控件
 * @param  event : 事件
 */
bool eventFilter(QObject *watched, QEvent *event) override; // 事件过滤器
/**
 * @brief drawAxes
 * @details 绘制数轴
 */
void drawAxes();
/**
 * @brief drawWorkspaceArcs
 * @details 绘制工作区间
 * @param  L1 : L1关节
 * @param  L2 : L2关节
 * @param  fastMode : 是否进行精密采样
 */
void drawWorkspaceArcs(double L1, double L2, bool fastMode = false);

/**
 * @brief drawAngleLimitWorkspace
 * @details 根据当前关节角度和姿态解绘制角度限制工作区间（完整：工作空间 + 极限圆弧）
 * @param  L1 : L1关节长度
 * @param  L2 : L2关节长度
 * @param  theta1_current : 当前关节1角度（弧度）
 * @param  theta2_current : 当前关节2角度（弧度）
 * @param  fastMode : 是否进行精密采样
 */
void drawAngleLimitWorkspace(double L1, double L2,
                             double theta1_current, double theta2_current,
                             bool fastMode = false);

/**
 * @brief drawJointLimitArcsOnly
 * @details 仅基于 ui->J1Angle / ui->J2Angle 和当前姿态解绘制左右极限圆弧
 *          不重新计算/更新工作空间，只刷新左右绿色/红色圆弧和姿态屏蔽区域。
 * @param  L1 : L1关节长度
 * @param  L2 : L2关节长度
 * @param  theta1_current : 当前关节1角度（弧度）
 * @param  theta2_current : 当前关节2角度（弧度）
 */
void drawJointLimitArcsOnly(double L1, double L2,
                            double theta1_current, double theta2_current);
/**
 * @brief drawRectCornerArcs
 * @details 将无矩形限制时生成的左右两条圆弧（绿色圆弧）涂成蓝色作为不可达区域
 * @param  L1 : 关节1长度
 * @param  L2 : 关节2长度
 * @param  theta1_current : 当前关节1角度
 * @param  theta2_current : 当前关节2角度
 * @param  isElbowDown : 当前姿态是否为"<"姿态
 * @param  leftFilledPath : 左侧圆弧的扇形填充路径
 * @param  rightFilledPath : 右侧圆弧的扇形填充路径
 */
void drawRectCornerArcs(double L1, double L2,
                        double theta1_current, double theta2_current,
                        bool isElbowDown,
                        const QPainterPath& leftFilledPath,
                        const QPainterPath& rightFilledPath);
/**
 * @brief Rect_Limit
 * @details 安全检测 -- 矩形限制
 * @param  Long : 长
 * @param  Width : 宽
 */
void Rect_Limit(double Long, double Width);
/**
 * @brief drawBlockCircles
 * @details 绘制障碍物圆
 */
void drawBlockCircles();
/**
 * @brief clearBlockCircles
 * @details 清除障碍物圆
 */
void clearBlockCircles();
/**
 * @brief isPointInWorkspaceLimit
 * @details 判断点迹是否不在红色或者蓝色限制区域
 * @param  point : 坐标点
 */
bool isPointInWorkspaceLimit(const QPointF& point) const; // 检查点是否在工作空间限制内（半圆或矩形）
/**
 * @brief areWaypointsWithinCurrentLimit
 * @details 判断点迹是否在矩形限制
 * @param  waypoints : 路径点列表
 */
bool areWaypointsWithinCurrentLimit(const std::vector<Point2D>& waypoints) const;
/**
 * @brief loadWorkModeConfig
 * @details 加载工作模式配置 -- 放入Config
 */
void loadWorkModeConfig();
void loadBlockCirclesConfig(bool drawCircles = true);
void saveBlockCirclesConfig();
/**
 * @brief drawRealtimeTrajectoryPoint
 * @details 绘制实时轨迹点，改为多段线形式
 * @param x 世界坐标X（mm）
 * @param y 世界坐标Y（mm）
 */
void drawRealtimeTrajectoryPoint(double x, double y);
/**
 * @brief clearRealtimeTrajectory
 * @details 清除实时轨迹
 * @param keepLastPoint 是否保留最后一个点
 */
void clearRealtimeTrajectory(bool keepLastPoint);
/**
 * @brief 更新并绘制SCARA机械臂关节动画
 * @param theta1 J1关节角度（弧度）
 * @param theta2 J2关节角度（弧度）
 * @param worldX 末端执行器世界坐标X（mm）
 * @param worldY 末端执行器世界坐标Y（mm）
 */
void updateJointAnimation(double theta1, double theta2, double worldX, double worldY);

/**
 * @brief sendTrajectoryToHost
 * @details 发送轨迹数据到主机
 * @param trajectory 逆解后的角度信息
 * @param worldPoints  世界坐标信息
 * @param j4Angles 可选的关节4角度数组（度），如果为空则使用默认值0
 */
void sendTrajectoryToHost(const std::vector<JointState>& trajectory,
                          const std::vector<QPointF>& worldPoints,
                          const std::vector<float>& j4Angles = std::vector<float>());
/**
 * @brief logJointPacketDegrees
 * @details 记录关节角度日志
 * @param js 逆解后的关节角度信息
 */
void logJointPacketDegrees(const JointState& js);
/**
 * @brief ShowKeyboard
 * @details 弹出键盘
 * @param targetWidget : 受控的控件
 */
void ShowKeyboard(QWidget *targetWidget);
/**
 * @brief resolveInputWidget
 * @details 从任意子控件向上寻找受支持的输入控件
 * @param widget : 受控的控件
 */
QWidget* resolveInputWidget(QWidget *widget) const;

// 键盘屏蔽功能
/**
 * @brief addKeyboardBlockedWidget
 * @details 添加需要屏蔽键盘的控件
 * @param widget : 受控的控件
 */
void addKeyboardBlockedWidget(QWidget *widget);
/**
 * @brief removeKeyboardBlockedWidget
 * @details 移除屏蔽的控件
 * @param widget : 受控的控件
 */
void removeKeyboardBlockedWidget(QWidget *widget);
/**
 * @brief isKeyboardBlocked
 * @details 检查控件是否被屏蔽
 * @param widget : 受控的控件
 */
bool isKeyboardBlocked(QWidget *widget) const;
//lys
/**
 * @brief displayImage
 * @details 显示图像至相机控件
 * @param image : 图像
 * @param title : 标题
 */
// --相机部分--
Camerar *m_camerar = nullptr;
QList<CameraParamConfig> m_paramConfigs;     // 用于初始化参数性质
QGraphicsPixmapItem *pixmapItem = nullptr;   // 存放图片的 QGraphicsPixmapItem
QGraphicsScene *m_scene_Camera;
// QGraphicsScene *m_scene_Camera2;
bool m_cameraInitialized = false;            // 相机初始化状态
bool m_imageDisplaySafe = true;  // 拍照临界区 -- 解决连续采集与启动之间采图/抓图竞争问题的关键
int InitCamerar();              // 初始化相机
int ConnectCamera();            // 连接相机
void displayImage(const cv::Mat& image, const QString& title = "");
void displayImage2(const cv::Mat& image, const QString& title = "");
int  DisplayImg();//此为硬触发的图像显示函数
int DisplayImg2();
void BtnStart_clicked();        // 启动函数
void BtnStop_clicked();        // 启动函数
int StartCameraContinuty();     // 连续采集
int StopCameraContinuty();      // 停止连续采集
void GetContinousImg();         // 连续采集实时显示
void HardTriggerImg();         // 硬触发实时显示

// -- 标定部分 --
// 九点机械坐标（手动记录）
QVector<QPointF> m_nineRobotPts;

// 九点像素坐标（自动检测）
QVector<QPointF> m_ninePixelPts;

PixelToRobotAffine m_px2rb;

/**
 * @brief tryBuildMappingIfReady
 * @details 计算 像素坐标-机械坐标 的标定映射文件
 */
void tryBuildMappingIfReady();

void processExistingNinePoints();

// 处理九点标定结果
void processNinePointCalibrationResult();


private slots:
/**
 * ==============================    private slots Function   =====================================
 */
/**
 * @brief FocusChanged
 * @details 焦点控制
 * @param old : 目前无用
 * @param now : 最新焦点控件
 */
void FocusChanged(QWidget* old, QWidget* now);

//lys
/**
 * @brief onSelectImageButtonClicked
 * @details lys -- 图片选择
 */
void onSelectImageButtonClicked();
/**
 * @brief onVisionnerProcessingCompleted
 * @details Visionner处理完成信号处理
 */
void onVisionnerProcessingCompleted(bool success, const QString& message);

/**
 * @brief onVisionnerCircleDetected
 * @details Visionner圆心检测信号处理
 */
void onVisionnerCircleDetected(const QPointF& center, int index);

public slots:
/**
 * ==============================    public slots Function   =====================================
 */

// 处理UI更新（从线程接收）
/**
 * @brief onUpdateJointAngles
 * @details 处理UI更新 -- 更新关节角度
 * @param deg1 : 关节1角度
 * @param deg2 : 关节2角度
 * @param deg3 : 关节3角度
 * @param deg4 : 关节4角度
 */
void onUpdateJointAngles(double deg1, double deg2, double height, double deg4);
/**
 * @brief onUpdateWorldCoords
 * @details 处理UI更新 -- 更新世界坐标
 * @param worldX : 世界坐标 X
 * @param worldY : 世界坐标 Y
 */
void onUpdateWorldCoords(double worldX, double worldY);
/**
 * @brief 同时更新关节角度和世界坐标，用于关节动画
 * @param deg1 J1角度（度）
 * @param deg2 J2角度（度）
 * @param worldX 世界坐标X（mm）
 * @param worldY 世界坐标Y（mm）
 */
void onUpdateJointAndWorld(double deg1, double deg2, double worldX, double worldY);

void onUpdatePredictedData(double angleDeg, double altitude);

void onResendingStateChanged(bool isResending);

// ------ 相机部分 ------
void BtnConnectCamera_clicked();    // 连接相机
void BtnContinousImg_clicked();     //连续采集图像

// ------ 标定部分 ------
void on_btnRecordCoord_clicked();   // 你的“记录坐标”按钮
void on_btnClearNine_clicked();     // 清空9点
void on_btnCalcMapping_clicked();   // 计算映射（也可以自动触发）
void onNinePixelPointsReady(const QVector<QPointF>& pts);
signals:


};
#endif // MAINWINDOW_H
