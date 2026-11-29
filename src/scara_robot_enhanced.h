/**
 * @file scara_robot_enhanced.h
 * @brief SCARA机器人运动学计算模块
 * @details 提供正运动学、逆运动学、轨迹规划和工作空间计算功能
 */

#ifndef SCARA_ROBOT_ENHANCED_H
#define SCARA_ROBOT_ENHANCED_H

//==============================================================================
// 标准库头文件
//==============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>
#include <QObject>
#include <QString>
#include <QPainterPath>
#include <QPolygonF>
#include <QPointF>

#include "public_macro.h"
//==============================================================================
// 数学常量
//==============================================================================

/** @brief 圆周率常量 */
constexpr double K_PI = 3.14159265358979323846;

/** @brief 角度转弧度系数 */
constexpr double DEG2RAD = K_PI / 180.0;

/** @brief 弧度转角度系数 */
constexpr double RAD2DEG = 180.0 / K_PI;

//==============================================================================
// 数据结构定义
//==============================================================================

/**
 * @brief 2D点结构体
 * @details 用于表示平面坐标点，支持基本向量运算
 */
struct Point2D
{
    double x = 0.0;  ///< X坐标
    double y = 0.0;  ///< Y坐标

    /** @brief 默认构造函数 */
    Point2D() = default;

    /**
     * @brief 带参构造函数
     * @param x_ X坐标
     * @param y_ Y坐标
     */
    Point2D(double x_, double y_) : x(x_), y(y_) {}

    /** @brief 相等比较运算符 */
    bool operator==(const Point2D& other) const
    {
        constexpr double kEpsilon = 1e-6;
        return std::abs(x - other.x) < kEpsilon &&
               std::abs(y - other.y) < kEpsilon;
    }

    /** @brief 向量加法 */
    Point2D operator+(const Point2D& other) const
    {
        return Point2D(x + other.x, y + other.y);
    }

    /** @brief 向量减法 */
    Point2D operator-(const Point2D& other) const
    {
        return Point2D(x - other.x, y - other.y);
    }

    /** @brief 标量乘法 */
    Point2D operator*(double scalar) const
    {
        return Point2D(x * scalar, y * scalar);
    }

    /** @brief 计算向量模长 */
    double norm() const { return std::sqrt(x * x + y * y); }

    /** @brief 计算与另一点的距离 */
    double distance(const Point2D& other) const
    {
        return (*this - other).norm();
    }
};

/**
 * @brief 关节状态结构体
 * @details 用于表示SCARA机器人两个旋转关节的角度状态
 */
struct JointState
{
    double theta1 = 0.0;  ///< 第一关节角度（弧度）
    double theta2 = 0.0;  ///< 第二关节角度（弧度）

    /** @brief 默认构造函数 */
    JointState() = default;

    /**
     * @brief 带参构造函数
     * @param t1 第一关节角度
     * @param t2 第二关节角度
     */
    JointState(double t1, double t2) : theta1(t1), theta2(t2) {}
};

/**
 * @brief 机器人朝向枚举
 * @details 定义机器人基座的安装方向
 */
enum class Orientation
{
    X_PLUS,   ///< 正X方向
    X_MINUS,  ///< 负X方向
    Y_PLUS,   ///< 正Y方向（默认）
    Y_MINUS   ///< 负Y方向
};

//==============================================================================
// ScaraRobotEnhanced类定义
//==============================================================================

/**
 * @brief SCARA机器人增强版运动学计算类
 * @details 提供完整的SCARA机器人运动学计算功能，包括：
 *          - 正运动学：由关节角度计算末端位置
 *          - 逆运动学：由末端位置计算关节角度
 *          - 轨迹规划：多点路径插值和优化
 *          - 工作空间计算：计算可达区域边界
 */
class ScaraRobotEnhanced : public QObject
{
    Q_OBJECT

public:
    //--------------------------------------------------------------------------
    // 嵌套类型定义
    //--------------------------------------------------------------------------

    /**
     * @brief 工作空间边界结构体
     * @details 存储机器人可达工作空间的XY边界
     */
    struct WorkspaceBounds
    {
        double x_min;  ///< X最小值
        double x_max;  ///< X最大值
        double y_min;  ///< Y最小值
        double y_max;  ///< Y最大值
    };

    /**
     * @brief 工作空间形状数据
     * @details 提供可达区域轮廓、不可达内区轮廓以及用于直接绘制的路径
     */
    struct WorkspaceShape
    {
        WorkspaceBounds bounds;    ///< 外包围盒
        QPolygonF outerContour;    ///< 可达区外轮廓
        QPolygonF innerContour;    ///< 不可达内区轮廓（空则表示从原点开始可达）
        QPainterPath reachablePath;///< 可达区路径（已设置OddEven填充规则，包含孔洞）
        QPainterPath forbiddenPath;///< 内部不可达填充路径
        QPainterPath angleForbiddenPath;///< 由于角度限制而不可达的区域路径（蓝色，不可规划） --- 很重要
    };

    //--------------------------------------------------------------------------
    // 构造函数
    //--------------------------------------------------------------------------

    /**
     * @brief 构造函数
     * @param L1 第一连杆长度（mm）
     * @param L2 第二连杆长度（mm）
     * @param orientation 机器人朝向（默认Y_PLUS）--- 0位
     * @param theta1_min 第一关节最小角度（弧度）
     * @param theta1_max 第一关节最大角度（弧度）
     * @param theta2_min 第二关节最小角度（弧度）
     * @param theta2_max 第二关节最大角度（弧度）
     * @param angle_tolerance 角度容差（弧度，默认1度）
     * @param max_angle_delta 最大角度变化（弧度，默认90度）
     * @param parent QObject父对象
     * @throws std::invalid_argument 如果连杆长度或容差参数无效
     */
    ScaraRobotEnhanced(double L1, double L2,
                       Orientation orientation = Orientation::Y_PLUS,
                       double theta1_min = -K_PI, double theta1_max = K_PI,
                       double theta2_min = -K_PI, double theta2_max = K_PI,
                       double angle_tolerance = 0.0175,
                       double max_angle_delta = K_PI / 2,
                       QObject *parent = nullptr);

    //--------------------------------------------------------------------------
    // 运动学计算接口
    //--------------------------------------------------------------------------
    void SetAngel(double theta1_min = -K_PI, double theta1_max = K_PI,
             double theta2_min = -K_PI, double theta2_max = K_PI,
             double angle_tolerance = 0.0175,
             double max_angle_delta = K_PI / 2);
    /**
     * @brief 正运动学计算
     * @param theta1 第一关节角度（弧度）
     * @param theta2 第二关节角度（弧度）
     * @return 包含两个Point2D的数组：[0]=关节1位置，[1]=末端执行器位置
     */
    std::array<Point2D, 2> forwardKinematics(double theta1, double theta2) const;

    /**
     * @brief 逆运动学计算（带连续性约束）
     * @param x 目标X坐标（mm）
     * @param y 目标Y坐标（mm）
     * @param prev_state 前一个关节状态（用于连续性约束）
     * @return 关节状态，如果无解则返回std::nullopt
     */
    std::optional<JointState> inverseKinematics(
        double x, double y,
        const std::optional<JointState>& prev_state = std::nullopt,
        bool enforce_angle_delta = true) const;

    /**
     * @brief 批量逆运动学计算
     * @param world_points 世界坐标点序列
     * @return 关节状态序列，如果任一点无解则返回std::nullopt
     */
    std::optional<std::vector<JointState>> worldToJointBatch(
        const std::vector<Point2D>& world_points) const;

    //--------------------------------------------------------------------------
    // 轨迹规划接口
    //--------------------------------------------------------------------------
    /**
     * @brief 检查轨迹段是否满足关节角度约束
     * @param start 起始点
     * @param end 终止点
     * @param interpolation_steps 插值步数（越高检查越精细）
     * @return 如果所有点都满足约束返回true，否则返回false并打印越界信息
     */
    bool checkTrajectoryConstraints(const Point2D& start, const Point2D& end,
                                    int interpolation_steps = 100);

    /**
     * @brief 检查单个点是否满足关节角度约束
     * @param point 要检查的点
     * @return 如果满足约束返回true，否则返回false
     */
    bool checkPointConstraints(const Point2D& point) const;
    /**
     * @brief 高级轨迹规划
     * @param waypoints 路径点序列
     * @param base_points_per_segment 每段基础插值点数（默认8）
     * @param max_subdivision_depth 最大细分深度（默认5）
     * @param closed_path 是否为闭合路径，true表示需要检查最后一点到第一点的约束（默认false）
     * @return 规划后的关节状态序列，如果规划失败则返回std::nullopt
     */
    std::optional<std::vector<JointState>> planTrajectory(
        const std::vector<Point2D>& waypoints,
        int base_points_per_segment = 8,
        int max_subdivision_depth = 5,
        bool closed_path = false);

    //--------------------------------------------------------------------------
    // 工作空间计算接口
    //--------------------------------------------------------------------------

    /**
     * @brief 计算工作空间边界
     * @param samples 采样点数（默认360）
     * @return 工作空间边界结构体
     */
    WorkspaceBounds computeWorkspaceBounds(int samples = 360) const;

    /**
     * @brief 生成完整工作空间绘制数据
     * @param radial_samples 极角采样数（越高轮廓越平滑，默认720）
     * @param search_iterations 半径二分迭代次数（默认22次）
     * @return 工作空间形状，包含可达区与不可达区路径
     */
    WorkspaceShape buildWorkspaceShape(int radial_samples = 720,
                                       int search_iterations = 22) const;

    /**
     * @brief 根据当前关节角度和姿态解生成角度限制工作空间形状（使用最大限制）
     * @details 专门针对 "<" 和 ">" 两种关节姿态解，使用最大角度限制生成工作空间
     *          设 MaxJ1 为关节1角度极值，MaxJ2 为关节2角度极值，则：
     *          - "<" 姿态：关节2角度范围为 (-MaxJ2, MaxJ1)
     *          - ">" 姿态：关节2角度范围为 (-MaxJ1, MaxJ2)
     *          本函数内部直接调用 AngleLimitspaceShapeMax，不再启用日常限制。
     * @param theta1_current 当前关节1角度（弧度，用于判断姿态解）
     * @param theta2_current 当前关节2角度（弧度，用于判断姿态解）
     * @param radial_samples 极角采样数（越高轮廓越平滑，默认720）
     * @param search_iterations 半径二分迭代次数（默认22次）
     * @return 工作空间形状，包含受限的可达区与不可达区路径
     */
    WorkspaceShape AngleLimitspaceShape(double theta1_current, double theta2_current,
                                        int radial_samples = 720,
                                        int search_iterations = 22) const;

    /**
     * @brief 根据当前关节角度和姿态解生成最大角度限制工作空间形状（用于绘制红色圆）
     * @details 专门针对 "<" 和 ">" 两种关节姿态解，使用最大角度限制生成工作空间
     *          设 MaxJ1 为关节1角度极值，MaxJ2 为关节2角度极值，则：
     *          - "<" 姿态：关节2角度范围为 (-MaxJ2, MaxJ1)
     *          - ">" 姿态：关节2角度范围为 (-MaxJ1, MaxJ2)
     * @param theta1_current 当前关节1角度（弧度，用于判断姿态解）
     * @param theta2_current 当前关节2角度（弧度，用于判断姿态解）
     * @param radial_samples 极角采样数（越高轮廓越平滑，默认720）
     * @param search_iterations 半径二分迭代次数（默认22次）
     * @return 工作空间形状，包含最大角度限制的可达区与不可达区路径
     */
    WorkspaceShape AngleLimitspaceShapeMax(double theta1_current, double theta2_current,
                                           int radial_samples = 720,
                                           int search_iterations = 22) const;

    //--------------------------------------------------------------------------
    // 参数访问接口
    //--------------------------------------------------------------------------

    /** @brief 获取第一连杆长度 */
    double getL1() const { return L1_; }

    /** @brief 获取第二连杆长度 */
    double getL2() const { return L2_; }

    /** @brief 获取机器人朝向 */
    Orientation getOrientation() const { return orientation_; }

    //--------------------------------------------------------------------------
    // 工具函数
    //--------------------------------------------------------------------------

    /**
     * @brief 角度归一化到[-π, π]
     * @param angle 输入角度（弧度）
     * @return 归一化后的角度
     */
    static double normalizeAngle(double angle);

    /**
     * @brief 计算两个角度的差值
     * @param a 角度a（弧度）
     * @param b 角度b（弧度）
     * @return 归一化后的角度差
     */
    double angleDifference(double a, double b) const
    {
        return normalizeAngle(a - b);
    }


signals:
    void ShowLog(QString msg, Log_color color = log_color_green);
private:
    //--------------------------------------------------------------------------
    // 成员变量
    //--------------------------------------------------------------------------

    double L1_;              ///< 第一连杆长度（mm）
    double L2_;              ///< 第二连杆长度（mm）
    Orientation orientation_; ///< 机器人朝向

    double theta1_min_;      ///< 第一关节最小角度限制
    double theta1_max_;      ///< 第一关节最大角度限制
    double theta2_min_;      ///< 第二关节最小角度限制
    double theta2_max_;      ///< 第二关节最大角度限制

    double angle_tolerance_; ///< 角度容差
    double max_angle_delta_; ///< 最大角度变化限制

    //--------------------------------------------------------------------------
    // 私有辅助函数
    //--------------------------------------------------------------------------

    /**
     * @brief 将世界坐标转换为内部坐标系
     * @param x 世界X坐标
     * @param y 世界Y坐标
     * @return 内部坐标系中的点
     */
    Point2D toPrime(double x, double y) const;

    /**
     * @brief 将内部坐标系转换为世界坐标
     * @param x_prime 内部X坐标
     * @param y_prime 内部Y坐标
     * @return 世界坐标系中的点
     */
    Point2D fromPrime(double x_prime, double y_prime) const;

    /**
     * @brief 将点投影到可达工作空间（保持方向）
     * @param pt 原始点
     * @return 投影后的点
     */
    Point2D clampToWorkspace(const Point2D& pt) const;

    /**
     * @brief 检查角度是否在有效范围内
     * @param theta 待检查的角度
     * @param min 最小角度
     * @param max 最大角度
     * @param dynamic_tolerance 动态容差（可选）
     * @return 角度是否有效
     */
    bool isAngleValid(double theta, double min, double max,
                      double dynamic_tolerance = 0.0) const;

    /**
     * @brief 线性插值
     * @param start 起始点
     * @param end 终止点
     * @param steps 插值步数
     * @return 插值点序列
     */
    std::vector<Point2D> interpolateLinear(const Point2D& start,
                                           const Point2D& end,
                                           int steps) const;

    /**
     * @brief Catmull-Rom样条插值
     * @param points 控制点序列
     * @param points_per_segment 每段插值点数
     * @return 插值后的点序列
     */
    std::vector<Point2D> interpolateCatmullRom(const std::vector<Point2D>& points,
                                               int points_per_segment) const;

    /**
     * @brief 自适应细分轨迹段
     * @param start 起始点
     * @param end 终止点
     * @param prev_state 前一个关节状态
     * @param base_points 基础插值点数
     * @param max_depth 最大细分深度
     * @param current_depth 当前细分深度
     * @return 细分后的关节状态序列
     * @throws std::runtime_error 如果达到最大细分深度仍无法求解
     */
    std::vector<JointState> refineSegment(
        const Point2D& start, const Point2D& end,
        const std::optional<JointState>& prev_state,
        int base_points, int max_depth, int current_depth = 0) const;
};

#endif // SCARA_ROBOT_ENHANCED_H
