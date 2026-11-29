/**
 * @file scara_robot_enhanced.cpp
 * @brief SCARA机器人运动学计算模块实现
 */

#include "scara_robot_enhanced.h"
#include "public_macro.h"
#include <numeric>
#include <limits>
#include <algorithm>
#include <QString>
#include <QObject>
#include <QRectF>
//==============================================================================
// 静态工具函数
//==============================================================================

double ScaraRobotEnhanced::normalizeAngle(double angle)
{
    angle = std::fmod(angle, 2.0 * K_PI);
    if (angle > K_PI)
    {
        angle -= 2.0 * K_PI;
    }
    if (angle < -K_PI)
    {
        angle += 2.0 * K_PI;
    }
    return angle;
}

//==============================================================================
// 构造函数
//==============================================================================

ScaraRobotEnhanced::ScaraRobotEnhanced(double L1, double L2,
                                       Orientation orientation,
                                       double theta1_min, double theta1_max,
                                       double theta2_min, double theta2_max,
                                       double angle_tolerance,
                                       double max_angle_delta,
                                       QObject *parent)
    : QObject(parent)
    , L1_(L1)
    , L2_(L2)
    , orientation_(orientation)
    , theta1_min_(std::min(theta1_min, theta1_max))
    , theta1_max_(std::max(theta1_min, theta1_max))
    , theta2_min_(std::min(theta2_min, theta2_max))
    , theta2_max_(std::max(theta2_min, theta2_max))
    , angle_tolerance_(angle_tolerance)
    , max_angle_delta_(max_angle_delta)
{
    if (L1_ <= 0 || L2_ <= 0)
    {
        throw std::invalid_argument("L1 and L2 must be positive.");
    }
    if (angle_tolerance_ <= 0 || max_angle_delta_ <= 0)
    {
        throw std::invalid_argument("Tolerance and max angle delta must be positive.");
    }
}
// 数据参数设定
void ScaraRobotEnhanced::SetAngel(double theta1_min, double theta1_max, double theta2_min, double theta2_max, double angle_tolerance, double max_angle_delta)
{
    this->theta1_min_ = theta1_min;
    this->theta1_max_ = theta1_max;
    this->theta2_min_ = theta2_min;
    this->theta2_max_ = theta2_max;
    this->angle_tolerance_ = angle_tolerance;
    this->max_angle_delta_= max_angle_delta;
    emit ShowLog(QString("theta1_min_ :%1、theta1_max_ :%2、theta2_min_ %3、theta2_max_ :%4")
    .arg(theta1_min_).arg(theta1_max_).arg(theta2_min_).arg(theta2_max_));
}

//==============================================================================
// 私有辅助函数
//==============================================================================

bool ScaraRobotEnhanced::isAngleValid(double theta, double min, double max,
                                      double dynamic_tolerance) const
{
    double norm = normalizeAngle(theta);
    double tolerance = (dynamic_tolerance > 0) ? dynamic_tolerance : angle_tolerance_;
    return (norm >= min - tolerance) && (norm <= max + tolerance);
}

Point2D ScaraRobotEnhanced::toPrime(double x, double y) const
{
    switch (orientation_)
    {
        case Orientation::Y_PLUS:
            return Point2D(y, -x);
        case Orientation::Y_MINUS:
            return Point2D(-y, x);
        case Orientation::X_PLUS:
            return Point2D(x, y);
        case Orientation::X_MINUS:
            return Point2D(-x, -y);
        default:
            return Point2D(x, y);
    }
}

Point2D ScaraRobotEnhanced::fromPrime(double x_prime, double y_prime) const
{
    switch (orientation_)
    {
        case Orientation::Y_PLUS:
            return Point2D(-y_prime, x_prime);
        case Orientation::Y_MINUS:
            return Point2D(y_prime, -x_prime);
        case Orientation::X_PLUS:
            return Point2D(x_prime, y_prime);
        case Orientation::X_MINUS:
            return Point2D(-x_prime, -y_prime);
        default:
            return Point2D(x_prime, y_prime);
    }
}

Point2D ScaraRobotEnhanced::clampToWorkspace(const Point2D& pt) const
{
    const double sumL = L1_ + L2_;
    const double diffL = std::abs(L1_ - L2_);
    const double r = pt.norm();

    if (r < 1e-9)
    {
        double target = std::clamp(r, diffL, sumL);
        if (target < 1e-9)
        {
            return Point2D(diffL, 0.0);
        }
        return Point2D(target, 0.0);
    }

    double target_r = std::clamp(r, diffL, sumL);
    double scale = target_r / r;
    return Point2D(pt.x * scale, pt.y * scale);
}

//==============================================================================
// 正运动学
//==============================================================================

std::array<Point2D, 2> ScaraRobotEnhanced::forwardKinematics(double theta1,
                                                             double theta2) const
{
    // 内部坐标系计算
    double x1_prime = L1_ * std::cos(theta1);
    double y1_prime = L1_ * std::sin(theta1);
    double x2_prime = x1_prime + L2_ * std::cos(theta1 + theta2);
    double y2_prime = y1_prime + L2_ * std::sin(theta1 + theta2);

    // 转换回世界坐标系
    Point2D joint1 = fromPrime(x1_prime, y1_prime);
    Point2D end_effector = fromPrime(x2_prime, y2_prime);

    return {joint1, end_effector};
}

//==============================================================================
// 逆运动学
//==============================================================================

std::optional<JointState> ScaraRobotEnhanced::inverseKinematics(
    double x, double y, const std::optional<JointState>& prev_state,
    bool enforce_angle_delta) const
{
    // 坐标转换到内部坐标系
    Point2D prime_pt = toPrime(x, y);
    double x_prime = prime_pt.x;
    double y_prime = prime_pt.y;

    double r_sq = x_prime * x_prime + y_prime * y_prime;
    double r = std::sqrt(r_sq);

    // 工作空间检查
    double sumL = L1_ + L2_;
    double diffL = std::abs(L1_ - L2_);

    constexpr double kWorkspaceEpsilon = 1e-2;
    if (r_sq > sumL * sumL + kWorkspaceEpsilon ||
        r_sq < diffL * diffL - kWorkspaceEpsilon)
    {
        return std::nullopt;
    }

    // 计算可能的解
    double cos_theta2 = (r_sq - L1_ * L1_ - L2_ * L2_) / (2.0 * L1_ * L2_);
    cos_theta2 = std::clamp(cos_theta2, -1.0, 1.0);

    double sin_abs = std::sqrt(std::max(0.0, 1.0 - cos_theta2 * cos_theta2));

    std::vector<JointState> valid_solutions;

    // 尝试两种肘部配置
    constexpr int kElbowSigns[] = {-1, 1};
    for (int sign : kElbowSigns)
    {
        double sin_theta2 = sign * sin_abs;
        double theta2 = std::atan2(sin_theta2, cos_theta2);

        double k1 = L1_ + L2_ * cos_theta2;
        double k2 = L2_ * sin_theta2;
        double theta1 = std::atan2(y_prime, x_prime) - std::atan2(k2, k1);

        theta1 = normalizeAngle(theta1);
        theta2 = normalizeAngle(theta2);

        // 动态容差：接近工作空间边界时放宽限制
        double distance_ratio = r / (L1_ + L2_);
        double dynamic_tolerance = angle_tolerance_ *
            (1.0 + 2.0 * std::max(0.0, distance_ratio - 0.95));

        if (isAngleValid(theta1, theta1_min_, theta1_max_, dynamic_tolerance) &&
            isAngleValid(theta2, theta2_min_, theta2_max_, dynamic_tolerance))
        {
            valid_solutions.emplace_back(theta1, theta2);
        }
    }

    if (valid_solutions.empty())
    {
        return std::nullopt;
    }

    // 连续性约束：防止θ2符号突变
    if (prev_state.has_value())
    {
        constexpr double kSafeZeroZone = 15.0 * DEG2RAD;  // 15度安全区

        double prev_theta2 = prev_state->theta2;
        double prev_sign = (prev_theta2 > 0) ? 1.0 : (prev_theta2 < 0) ? -1.0 : 0.0;

        std::vector<JointState> continuous_solutions;

        for (const auto& sol : valid_solutions)
        {
            bool in_safe_zone = std::abs(sol.theta2) <= kSafeZeroZone;
            bool same_sign = (std::abs(sol.theta2) > 1e-6) &&
                             ((sol.theta2 > 0 && prev_sign >= 0) ||
                              (sol.theta2 < 0 && prev_sign <= 0));

            if (in_safe_zone || same_sign)
            {
                continuous_solutions.push_back(sol);
            }
        }

        if (!continuous_solutions.empty())
        {
            valid_solutions = std::move(continuous_solutions);
        }
        else
        {
            return std::nullopt;  // 需要细分
        }

        // 角度变化限制
        std::vector<JointState> candidate_solutions = valid_solutions;
        if (enforce_angle_delta)
        {
            std::vector<JointState> delta_valid_solutions;
            for (const auto& sol : valid_solutions)
            {
                double delta1 = std::abs(angleDifference(sol.theta1, prev_state->theta1));
                double delta2 = std::abs(angleDifference(sol.theta2, prev_state->theta2));

                if (delta1 <= max_angle_delta_ && delta2 <= max_angle_delta_)
                {
                    delta_valid_solutions.push_back(sol);
                }
            }

            if (delta_valid_solutions.empty())
            {
                return std::nullopt;  // 需要细分
            }
            candidate_solutions = std::move(delta_valid_solutions);
        }

        // 选择最接近前一个状态的解
        auto best = std::min_element(
            candidate_solutions.begin(),
            candidate_solutions.end(),
            [&](const JointState& a, const JointState& b)
            {
                double dist_a = std::abs(a.theta1 - prev_state->theta1) +
                                std::abs(a.theta2 - prev_state->theta2);
                double dist_b = std::abs(b.theta1 - prev_state->theta1) +
                                std::abs(b.theta2 - prev_state->theta2);
                return dist_a < dist_b;
            });
        return *best;
    }
    else
    {
        // 初始点：优先选择肘部向下的解
        auto elbow_down = std::find_if(
            valid_solutions.begin(),
            valid_solutions.end(),
            [](const JointState& s) { return s.theta2 <= 0; });

        return (elbow_down != valid_solutions.end()) ? *elbow_down : valid_solutions[0];
    }
}

std::optional<std::vector<JointState>> ScaraRobotEnhanced::worldToJointBatch(
    const std::vector<Point2D>& world_points) const
{
    if (world_points.empty())
    {
        return std::nullopt;
    }

    std::vector<JointState> joint_states;
    std::optional<JointState> prev_state = std::nullopt;

    for (const auto& point : world_points)
    {
        auto ik_result = inverseKinematics(point.x, point.y, prev_state, false);

        if (!ik_result)
        {
            return std::nullopt;  // 任何一个点转换失败，整个批量转换失败
        }

        joint_states.push_back(*ik_result);
        prev_state = *ik_result;
    }

    return joint_states;
}

//==============================================================================
// 路径插值
//==============================================================================

std::vector<Point2D> ScaraRobotEnhanced::interpolateLinear(
    const Point2D& start, const Point2D& end, int steps) const
{
    std::vector<Point2D> points;
    if (steps <= 0)
    {
        return points;
    }

    points.reserve(steps + 1);
    for (int i = 0; i <= steps; ++i)
    {
        double t = static_cast<double>(i) / steps;
        points.emplace_back(
            start.x + t * (end.x - start.x),
            start.y + t * (end.y - start.y));
    }
    return points;
}

std::vector<Point2D> ScaraRobotEnhanced::interpolateCatmullRom(
    const std::vector<Point2D>& points, int points_per_segment) const
{
    if (points.size() < 2)
    {
        return points;
    }

    // 过滤重复点
    constexpr double kMinPointDistance = 1e-3;
    std::vector<Point2D> filtered{points[0]};
    for (size_t i = 1; i < points.size(); ++i)
    {
        if (points[i].distance(filtered.back()) > kMinPointDistance)
        {
            filtered.push_back(points[i]);
        }
    }

    if (filtered.size() < 2)
    {
        return filtered;
    }
    if (filtered.size() == 2)
    {
        return interpolateLinear(filtered[0], filtered[1], points_per_segment);
    }

    std::vector<Point2D> result;

    for (size_t i = 0; i < filtered.size(); ++i)
    {
        const Point2D& P0 = (i == 0) ? filtered[0] : filtered[i - 1];
        const Point2D& P1 = filtered[i];
        const Point2D& P2 = (i == filtered.size() - 1) ? filtered.back() : filtered[i + 1];
        const Point2D& P3 = (i >= filtered.size() - 2) ? filtered.back() : filtered[i + 2];

        // 简化的Catmull-Rom实现
        for (int j = 0; j < points_per_segment; ++j)
        {
            double t = static_cast<double>(j) / points_per_segment;
            double t2 = t * t;
            double t3 = t2 * t;

            Point2D point = P1 * 2.0 + (P2 - P0) * t +
                            (P0 * 2.0 - P1 * 5.0 + P2 * 4.0 - P3) * t2 +
                            (P0 * (-1.0) + P1 * 3.0 - P2 * 3.0 + P3) * t3;
            point = point * 0.5;

            if (i == 0 || j > 0)  // 避免重复点
            {
                result.push_back(point);
            }
        }
    }

    // 添加终点
    result.push_back(filtered.back());
    return result;
}

//==============================================================================
// 轨迹规划
//==============================================================================

std::vector<JointState> ScaraRobotEnhanced::refineSegment(
    const Point2D& start, const Point2D& end,
    const std::optional<JointState>& prev_state,
    int base_points, int max_depth, int current_depth) const
{
    if (current_depth > max_depth)
    {
        QString error_msg = QString("Maximum subdivision depth reached (current: %1, max: %2) at segment (%.3f, %.3f) -> (%.3f, %.3f)")
                            .arg(current_depth).arg(max_depth)
                            .arg(start.x, 0, 'f', 3).arg(start.y, 0, 'f', 3)
                            .arg(end.x, 0, 'f', 3).arg(end.y, 0, 'f', 3);
        throw std::runtime_error(error_msg.toStdString());
    }

    // 生成插值点
    const Point2D safe_start = clampToWorkspace(start);
    const Point2D safe_end = clampToWorkspace(end);

    auto interp_points = interpolateCatmullRom({safe_start, safe_end}, base_points);
    if (interp_points.size() < 2)
    {
        interp_points = {safe_start, safe_end};
    }

    std::vector<JointState> trajectory;
    std::optional<JointState> current_prev = prev_state;

    for (size_t i = 0; i < interp_points.size(); ++i)
    {
        const auto safe_point = clampToWorkspace(interp_points[i]);
        auto ik = inverseKinematics(safe_point.x, safe_point.y, current_prev);

        if (!ik)
        {
            // 需要细分：递归处理
            Point2D mid((safe_start.x + safe_end.x) * 0.5,
                        (safe_start.y + safe_end.y) * 0.5);
            mid = clampToWorkspace(mid);

            auto left_traj = refineSegment(safe_start, mid, prev_state,
                                           base_points, max_depth, current_depth + 1);
            if (left_traj.empty())
            {
                QString error_msg = QString("Subdivision failed for left segment at depth %1: (%.3f, %.3f) -> (%.3f, %.3f)")
                                    .arg(current_depth + 1)
                                    .arg(safe_start.x, 0, 'f', 3).arg(safe_start.y, 0, 'f', 3)
                                    .arg(mid.x, 0, 'f', 3).arg(mid.y, 0, 'f', 3);
                throw std::runtime_error(error_msg.toStdString());
            }

            auto right_traj = refineSegment(mid, safe_end, left_traj.back(),
                                            base_points, max_depth, current_depth + 1);
            if (right_traj.empty())
            {
                QString error_msg = QString("Subdivision failed for right segment at depth %1: (%.3f, %.3f) -> (%.3f, %.3f)")
                                    .arg(current_depth + 1)
                                    .arg(mid.x, 0, 'f', 3).arg(mid.y, 0, 'f', 3)
                                    .arg(safe_end.x, 0, 'f', 3).arg(safe_end.y, 0, 'f', 3);
                throw std::runtime_error(error_msg.toStdString());
            }

            // 合并轨迹（避免重复中点）
            trajectory.insert(trajectory.end(), left_traj.begin(), left_traj.end() - 1);
            trajectory.insert(trajectory.end(), right_traj.begin(), right_traj.end());
            return trajectory;
        }

        trajectory.push_back(*ik);
        current_prev = *ik;
    }

    return trajectory;
}

// std::optional<std::vector<JointState>> ScaraRobotEnhanced::planTrajectory(
//     const std::vector<Point2D>& waypoints,
//     int base_points_per_segment,
//     int max_subdivision_depth) const
// {
//     if (waypoints.size() < 2)
//     {
//         return std::nullopt;
//     }

//     // 过滤重复点
//     constexpr double kMinPointDistance = 1e-3;
//     std::vector<Point2D> filtered{waypoints[0]};
//     for (size_t i = 1; i < waypoints.size(); ++i)
//     {
//         if (waypoints[i].distance(filtered.back()) > kMinPointDistance)
//         {
//             filtered.push_back(waypoints[i]);
//         }
//     }

//     if (filtered.size() < 2)
//     {
//         return std::nullopt;
//     }

//     std::vector<Point2D> safe_points;
//     safe_points.reserve(filtered.size());
//     for (const auto& pt : filtered)
//     {
//         safe_points.push_back(clampToWorkspace(pt));
//     }

//     const int effective_base = std::max(1, base_points_per_segment);

//     auto buildDensePath = [&](const std::vector<Point2D>& pts)
//     {
//         if (pts.size() < 2)
//         {
//             return pts;
//         }
//         std::vector<Point2D> dense;
//         dense.reserve((pts.size() - 1) * (effective_base + 1));
//         for (size_t i = 0; i < pts.size() - 1; ++i)
//         {
//             auto segment = interpolateLinear(pts[i], pts[i + 1], effective_base);
//             if (segment.empty())
//             {
//                 continue;
//             }
//             if (!dense.empty())
//             {
//                 dense.insert(dense.end(), segment.begin() + 1, segment.end());
//             }
//             else
//             {
//                 dense.insert(dense.end(), segment.begin(), segment.end());
//             }
//         }
//         return dense;
//     };

//     try
//     {
//         std::vector<JointState> full_trajectory;

//         // 规划第一段（无前状态）
//         auto first_segment = refineSegment(
//             safe_points[0], safe_points[1], std::nullopt,
//             effective_base, max_subdivision_depth);
//         full_trajectory.insert(full_trajectory.end(),
//                                first_segment.begin(), first_segment.end());

//         // 规划后续段（传递前状态）
//         for (size_t i = 1; i < safe_points.size() - 1; ++i)
//         {
//             auto prev_state = full_trajectory.back();
//             auto segment = refineSegment(
//                 safe_points[i], safe_points[i + 1], prev_state,
//                 effective_base, max_subdivision_depth);

//             // 跳过重复起点
//             if (!segment.empty())
//             {
//                 full_trajectory.insert(full_trajectory.end(),
//                                        segment.begin() + 1, segment.end());
//             }
//         }

//         return full_trajectory;
//     }
//     catch (const std::exception&)
//     {
//         auto dense_path = buildDensePath(safe_points);
//         auto fallback = worldToJointBatch(dense_path);
//         if (fallback)
//         {
//             return fallback;
//         }
//         fallback = worldToJointBatch(safe_points);
//         return fallback;
//     }
// }
// 在私有辅助函数部分添加实现：

bool ScaraRobotEnhanced::checkPointConstraints(const Point2D& point) const
{
    auto ik_result = inverseKinematics(point.x, point.y, std::nullopt, false);
    if (!ik_result) {
        return false; // 点不可达
    }

    // 检查关节角度是否在约束范围内
    const JointState& state = *ik_result;
    return isAngleValid(state.theta1, theta1_min_, theta1_max_) &&
           isAngleValid(state.theta2, theta2_min_, theta2_max_);
}

bool ScaraRobotEnhanced::checkTrajectoryConstraints(const Point2D& start,
                                                    const Point2D& end,
                                                    int interpolation_steps)
{
    if (interpolation_steps <= 0)
    {
        interpolation_steps = 1;
    }

    // 生成插值点进行精细检查
    const auto interp_points = interpolateLinear(start, end, interpolation_steps);

    for (size_t i = 0; i < interp_points.size(); ++i)
    {
        if (checkPointConstraints(interp_points[i]))
        {
            continue;
        }

        const double t = static_cast<double>(i) / interpolation_steps;
        const Point2D violation_point = start + (end - start) * t;
        emit ShowLog(QString("角度约束越界: 插值点 (%1, %2)，t=%3")
                         .arg(violation_point.x, 0, 'f', 3)
                         .arg(violation_point.y, 0, 'f', 3)
                         .arg(t, 0, 'f', 3),
                     log_color_red);
        return false;
    }

    return true;
}

// 修改 planTrajectory 函数，在开始规划前进行约束检查 --- 这个有点问题
std::optional<std::vector<JointState>> ScaraRobotEnhanced::planTrajectory(
    const std::vector<Point2D>& waypoints,
    int base_points_per_segment,
    int max_subdivision_depth,
    bool closed_path)
{
    if (waypoints.size() < 2)
    {
        return std::nullopt;
    }

    // 首先进行约束检查
    emit ShowLog("开始轨迹约束检查...", log_color_blue);

    bool constraints_satisfied = true;
    const double interpolation_spacing = 0.01; // 插值点间距为0.01
    
    // 检查相邻路径段（从第0点到倒数第二点）
    for (size_t i = 0; i < waypoints.size() - 1; ++i) {
        // 根据两点之间的距离动态计算插值步数，间距为0.01
        double segment_distance = waypoints[i].distance(waypoints[i+1]);
        int interpolation_steps = static_cast<int>(std::ceil(segment_distance / interpolation_spacing));
        // 确保至少为1，以便检查起点和终点
        if (interpolation_steps < 1) {
            interpolation_steps = 1;
        }
        
        if (!checkTrajectoryConstraints(waypoints[i], waypoints[i+1], interpolation_steps)) {
            constraints_satisfied = false;
            emit ShowLog(QString("路径段 %1 -> %2 角度约束检查失败")
                        .arg(i).arg(i+1), log_color_red);
        }
    }
    
    // 如果 closed_path 为 true，检查闭合路径（从最后一点到第一点）
    if (closed_path && waypoints.size() >= 2)
    {
        double segment_distance = waypoints[waypoints.size() - 1].distance(waypoints[0]);
        int interpolation_steps = static_cast<int>(std::ceil(segment_distance / interpolation_spacing));
        if (interpolation_steps < 1) {
            interpolation_steps = 1;
        }

        if (!checkTrajectoryConstraints(waypoints[waypoints.size() - 1], waypoints[0], interpolation_steps))
        {
            constraints_satisfied = false;
            emit ShowLog(QString("闭合路径段（最后一点 -> 第一点）角度约束检查失败"), log_color_red);
        }
        else
        {
            emit ShowLog(QString("闭合路径段（最后一点 -> 第一点）角度约束检查通过"), log_color_green);
        }
    }
    
    if (!constraints_satisfied)
    {
        emit ShowLog("逆解失败: 路径段存在角度约束越界，无法规划轨迹", log_color_red);
        return std::nullopt;
    }
    
    emit ShowLog("所有路径段均满足角度约束", log_color_green);

    // 原有的轨迹规划代码保持不变...
    // 过滤重复点
    constexpr double kMinPointDistance = 1e-3;
    std::vector<Point2D> filtered{waypoints[0]};
    for (size_t i = 1; i < waypoints.size(); ++i)
    {
        if (waypoints[i].distance(filtered.back()) > kMinPointDistance)
        {
            filtered.push_back(waypoints[i]);
        }
    }

    if (filtered.size() < 2)
    {
        return std::nullopt;
    }

    std::vector<Point2D> safe_points;
    safe_points.reserve(filtered.size());
    for (const auto& pt : filtered)
    {
        safe_points.push_back(clampToWorkspace(pt));
    }

    const int effective_base = std::max(1, base_points_per_segment);

    auto buildDensePath = [&](const std::vector<Point2D>& pts)
    {
        if (pts.size() < 2)
        {
            return pts;
        }
        std::vector<Point2D> dense;
        dense.reserve((pts.size() - 1) * (effective_base + 1));
        for (size_t i = 0; i < pts.size() - 1; ++i)
        {
            auto segment = interpolateLinear(pts[i], pts[i + 1], effective_base);
            if (segment.empty())
            {
                continue;
            }
            if (!dense.empty())
            {
                dense.insert(dense.end(), segment.begin() + 1, segment.end());
            }
            else
            {
                dense.insert(dense.end(), segment.begin(), segment.end());
            }
        }
        return dense;
    };

    try
    {
        std::vector<JointState> full_trajectory;

        // 规划第一段（无前状态）
        emit ShowLog(QString("开始规划第一段: 起点(%.3f, %.3f), 终点(%.3f, %.3f)")
                    .arg(safe_points[0].x, 0, 'f', 3)
                    .arg(safe_points[0].y, 0, 'f', 3)
                    .arg(safe_points[1].x, 0, 'f', 3)
                    .arg(safe_points[1].y, 0, 'f', 3), log_color_blue);
        
        std::vector<JointState> first_segment;
        try
        {
            first_segment = refineSegment(
                safe_points[0], safe_points[1], std::nullopt,
                effective_base, max_subdivision_depth);
        }
        catch (const std::runtime_error& e)
        {
            emit ShowLog(QString("第一段 refineSegment 抛出异常: %1").arg(e.what()), log_color_red);
            // 尝试诊断：检查起点和终点的 IK 可行性
            auto start_ik = inverseKinematics(safe_points[0].x, safe_points[0].y, std::nullopt);
            auto end_ik = inverseKinematics(safe_points[1].x, safe_points[1].y, std::nullopt);
            
            if (!start_ik)
            {
                emit ShowLog(QString("  诊断: 起点 (%1, %2) IK 无解")
                            .arg(safe_points[0].x, 0, 'f', 3)
                            .arg(safe_points[0].y, 0, 'f', 3), log_color_red);
            }
            else
            {
                emit ShowLog(QString("  诊断: 起点 (%1, %2) IK 有解: θ1=%3°, θ2=%4°")
                            .arg(safe_points[0].x, 0, 'f', 3)
                            .arg(safe_points[0].y, 0, 'f', 3)
                            .arg(start_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                            .arg(start_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
            }
            
            if (!end_ik)
            {
                emit ShowLog(QString("  诊断: 终点 (%1, %2) IK 无解")
                            .arg(safe_points[1].x, 0, 'f', 3)
                            .arg(safe_points[1].y, 0, 'f', 3), log_color_red);
            }
            else
            {
                emit ShowLog(QString("  诊断: 终点 (%1, %2) IK 有解: θ1=%3°, θ2=%4°")
                            .arg(safe_points[1].x, 0, 'f', 3)
                            .arg(safe_points[1].y, 0, 'f', 3)
                            .arg(end_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                            .arg(end_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
            }
            
            // 尝试使用 fallback
            auto dense_path = buildDensePath(safe_points);
            auto fallback = worldToJointBatch(dense_path);
            if (fallback)
            {
                emit ShowLog("使用 fallback (dense_path) 成功", log_color_green);
                return fallback;
            }
            fallback = worldToJointBatch(safe_points);
            if (fallback)
            {
                emit ShowLog("使用 fallback (safe_points) 成功", log_color_green);
                return fallback;
            }
            emit ShowLog("所有 fallback 方法均失败", log_color_red);
            return std::nullopt;
        }
        catch (const std::exception& e)
        {
            emit ShowLog(QString("第一段 refineSegment 抛出未知异常: %1").arg(e.what()), log_color_red);
            // 尝试使用 fallback
            auto dense_path = buildDensePath(safe_points);
            auto fallback = worldToJointBatch(dense_path);
            if (fallback)
            {
                return fallback;
            }
            fallback = worldToJointBatch(safe_points);
            return fallback;
        }
        
        // 检查第一段是否为空
        if (first_segment.empty())
        {
            emit ShowLog("第一段轨迹规划失败（返回空向量）", log_color_red);
            emit ShowLog(QString("  起点: (%.3f, %.3f), 终点: (%.3f, %.3f)")
                        .arg(safe_points[0].x, 0, 'f', 3)
                        .arg(safe_points[0].y, 0, 'f', 3)
                        .arg(safe_points[1].x, 0, 'f', 3)
                        .arg(safe_points[1].y, 0, 'f', 3), log_color_red);
            
            // 尝试诊断：检查起点和终点的 IK 可行性
            auto start_ik = inverseKinematics(safe_points[0].x, safe_points[0].y, std::nullopt);
            auto end_ik = inverseKinematics(safe_points[1].x, safe_points[1].y, std::nullopt);
            
            if (!start_ik)
            {
                emit ShowLog("  诊断: 起点 IK 无解", log_color_red);
            }
            else
            {
                emit ShowLog(QString("  诊断: 起点 IK 有解: θ1=%1°, θ2=%2°")
                            .arg(start_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                            .arg(start_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
            }
            
            if (!end_ik)
            {
                emit ShowLog("  诊断: 终点 IK 无解", log_color_red);
            }
            else
            {
                emit ShowLog(QString("  诊断: 终点 IK 有解: θ1=%1°, θ2=%2°")
                            .arg(end_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                            .arg(end_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
            }
            
            // 尝试使用 fallback
            auto dense_path = buildDensePath(safe_points);
            auto fallback = worldToJointBatch(dense_path);
            if (fallback)
            {
                emit ShowLog("使用 fallback (dense_path) 成功", log_color_green);
                return fallback;
            }
            fallback = worldToJointBatch(safe_points);
            if (fallback)
            {
                emit ShowLog("使用 fallback (safe_points) 成功", log_color_green);
                return fallback;
            }
            emit ShowLog("所有 fallback 方法均失败", log_color_red);
            return std::nullopt;
        }
        
        emit ShowLog(QString("第一段规划成功，包含 %1 个点").arg(first_segment.size()), log_color_green);
        
        full_trajectory.insert(full_trajectory.end(),
                               first_segment.begin(), first_segment.end());
        // 规划后续段（传递前状态）
        for (size_t i = 1; i < safe_points.size() - 1; ++i)
        {
            auto prev_state = full_trajectory.back();
            
            // 输出段信息用于调试
            // emit ShowLog(QString("开始规划路径段 %1 -> %2: 起点(%.3f, %.3f), 终点(%.3f, %.3f)")
            //             .arg(i).arg(i+1)
            //             .arg(safe_points[i].x, 0, 'f', 3)
            //             .arg(safe_points[i].y, 0, 'f', 3)
            //             .arg(safe_points[i+1].x, 0, 'f', 3)
            //             .arg(safe_points[i+1].y, 0, 'f', 3), log_color_blue);
            
            std::vector<JointState> segment;
            try
            {
                segment = refineSegment(
                    safe_points[i], safe_points[i + 1], prev_state,
                    effective_base, max_subdivision_depth);
            }
            catch (const std::runtime_error& e)
            {
                emit ShowLog(QString("路径段 %1 -> %2 refineSegment 抛出异常: %3")
                            .arg(i).arg(i+1).arg(e.what()), log_color_red);
                // 尝试诊断：检查起点和终点的 IK 可行性
                auto start_ik = inverseKinematics(safe_points[i].x, safe_points[i].y, prev_state);
                auto end_ik = inverseKinematics(safe_points[i+1].x, safe_points[i+1].y, std::nullopt);
                
                if (!start_ik)
                {
                    emit ShowLog(QString("  诊断: 起点 (%1, %2) IK 无解")
                                .arg(safe_points[i].x, 0, 'f', 3)
                                .arg(safe_points[i].y, 0, 'f', 3), log_color_red);
                }
                else
                {
                    emit ShowLog(QString("  诊断: 起点 (%1, %2) IK 有解: θ1=%3°, θ2=%4°")
                                .arg(safe_points[i].x, 0, 'f', 3)
                                .arg(safe_points[i].y, 0, 'f', 3)
                                .arg(start_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                                .arg(start_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
                }
                
                if (!end_ik)
                {
                    emit ShowLog(QString("  诊断: 终点 (%1, %2) IK 无解")
                                .arg(safe_points[i+1].x, 0, 'f', 3)
                                .arg(safe_points[i+1].y, 0, 'f', 3), log_color_red);
                }
                else
                {
                    emit ShowLog(QString("  诊断: 终点 (%1, %2) IK 有解: θ1=%3°, θ2=%4°")
                                .arg(safe_points[i+1].x, 0, 'f', 3)
                                .arg(safe_points[i+1].y, 0, 'f', 3)
                                .arg(end_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                                .arg(end_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
                }
                
                // 如果某个段失败，尝试使用 fallback
                auto dense_path = buildDensePath(safe_points);
                auto fallback = worldToJointBatch(dense_path);
                if (fallback)
                {
                    emit ShowLog("使用 fallback (dense_path) 成功", log_color_green);
                    return fallback;
                }
                fallback = worldToJointBatch(safe_points);
                if (fallback)
                {
                    emit ShowLog("使用 fallback (safe_points) 成功", log_color_green);
                    return fallback;
                }
                emit ShowLog("所有 fallback 方法均失败", log_color_red);
                return std::nullopt;
            }
            catch (const std::exception& e)
            {
                emit ShowLog(QString("路径段 %1 -> %2 refineSegment 抛出未知异常: %3")
                            .arg(i).arg(i+1).arg(e.what()), log_color_red);
                // 如果某个段失败，尝试使用 fallback
                auto dense_path = buildDensePath(safe_points);
                auto fallback = worldToJointBatch(dense_path);
                if (fallback)
                {
                    return fallback;
                }
                fallback = worldToJointBatch(safe_points);
                return fallback;
            }
            
            // 检查段是否为空
            if (segment.empty())
            {
                emit ShowLog(QString("路径段 %1 -> %2 轨迹规划失败（返回空向量）")
                            .arg(i).arg(i+1), log_color_red);
                emit ShowLog(QString("  起点: (%.3f, %.3f), 终点: (%.3f, %.3f)")
                            .arg(safe_points[i].x, 0, 'f', 3)
                            .arg(safe_points[i].y, 0, 'f', 3)
                            .arg(safe_points[i+1].x, 0, 'f', 3)
                            .arg(safe_points[i+1].y, 0, 'f', 3), log_color_red);
                
                // 尝试诊断：检查起点和终点的 IK 可行性
                auto start_ik = inverseKinematics(safe_points[i].x, safe_points[i].y, prev_state);
                auto end_ik = inverseKinematics(safe_points[i+1].x, safe_points[i+1].y, std::nullopt);
                
                if (!start_ik)
                {
                    emit ShowLog("  诊断: 起点 IK 无解", log_color_red);
                }
                else
                {
                    emit ShowLog(QString("  诊断: 起点 IK 有解: θ1=%1°, θ2=%2°")
                                .arg(start_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                                .arg(start_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
                }
                
                if (!end_ik)
                {
                    emit ShowLog("  诊断: 终点 IK 无解", log_color_red);
                }
                else
                {
                    emit ShowLog(QString("  诊断: 终点 IK 有解: θ1=%1°, θ2=%2°")
                                .arg(end_ik->theta1 * 180.0 / M_PI, 0, 'f', 2)
                                .arg(end_ik->theta2 * 180.0 / M_PI, 0, 'f', 2), log_color_green);
                }
                
                // 如果某个段失败，尝试使用 fallback
                auto dense_path = buildDensePath(safe_points);
                auto fallback = worldToJointBatch(dense_path);
                if (fallback)
                {
                    emit ShowLog("使用 fallback (dense_path) 成功", log_color_green);
                    return fallback;
                }
                fallback = worldToJointBatch(safe_points);
                if (fallback)
                {
                    emit ShowLog("使用 fallback (safe_points) 成功", log_color_green);
                    return fallback;
                }
                emit ShowLog("所有 fallback 方法均失败", log_color_red);
                return std::nullopt;
            }
            
            // emit ShowLog(QString("路径段 %1 -> %2 规划成功，包含 %3 个点")
            //             .arg(i).arg(i+1).arg(segment.size()), log_color_green);

            // 跳过重复起点
            full_trajectory.insert(full_trajectory.end(),
                                   segment.begin() + 1, segment.end());
        }
        // 闭合路径：仅需提前完成角度约束检查，不再补回起点，避免重复点
        if (closed_path && safe_points.size() >= 2)
        {
            emit ShowLog("闭合路径已完成角度约束检查，首尾不再补点", log_color_green);
        }
        // 检查最终轨迹是否为空
        if (full_trajectory.empty())
        {
            emit ShowLog("轨迹规划完成但结果为空", log_color_red);
            // 尝试使用 fallback
            auto dense_path = buildDensePath(safe_points);
            auto fallback = worldToJointBatch(dense_path);
            if (fallback)
            {
                return fallback;
            }
            fallback = worldToJointBatch(safe_points);
            return fallback;
        }
        return full_trajectory;
    }
    catch (const std::exception&)
    {
        auto dense_path = buildDensePath(safe_points);
        auto fallback = worldToJointBatch(dense_path);
        if (fallback)
        {
            return fallback;
        }
        fallback = worldToJointBatch(safe_points);
        return fallback;
    }
}
//==============================================================================
// 工作空间计算
//==============================================================================

ScaraRobotEnhanced::WorkspaceBounds ScaraRobotEnhanced::computeWorkspaceBounds(
    int samples) const
{
    if (samples <= 0)
    {
        samples = 360;
    }

    double x_min = std::numeric_limits<double>::max();
    double x_max = std::numeric_limits<double>::lowest();
    double y_min = std::numeric_limits<double>::max();
    double y_max = std::numeric_limits<double>::lowest();

    for (int i = 0; i <= samples; ++i)
    {
        double t1 = theta1_min_ +
            (theta1_max_ - theta1_min_) * static_cast<double>(i) / samples;

        for (int j = 0; j <= samples; ++j)
        {
            double t2 = theta2_min_ +
                (theta2_max_ - theta2_min_) * static_cast<double>(j) / samples;

            auto positions = forwardKinematics(t1, t2);
            const auto& end_effector = positions[1];

            x_min = std::min(x_min, end_effector.x);
            x_max = std::max(x_max, end_effector.x);
            y_min = std::min(y_min, end_effector.y);
            y_max = std::max(y_max, end_effector.y);
        }
    }

    return WorkspaceBounds{x_min, x_max, y_min, y_max};
}

ScaraRobotEnhanced::WorkspaceShape ScaraRobotEnhanced::buildWorkspaceShape(
    int radial_samples, int search_iterations) const
{
    if (radial_samples < 36)
    {
        radial_samples = 36; // 避免采样过稀导致形状缺口
    }
    if (search_iterations < 8)
    {
        search_iterations = 8;
    }

    const double r_max = std::max(0.0, L1_ + L2_);
    const double eps = 1e-4;

    auto isReachable = [&](double x, double y) -> bool
    {
        return inverseKinematics(x, y, std::nullopt, false).has_value();
    };

    // 严格的可达性检查（用于内轮廓搜索，不使用动态容差）
    auto isReachableStrict = [&](double x, double y) -> bool
    {
        // 坐标转换到内部坐标系
        Point2D prime_pt = toPrime(x, y);
        double x_prime = prime_pt.x;
        double y_prime = prime_pt.y;
        double r_sq = x_prime * x_prime + y_prime * y_prime;
        double r = std::sqrt(r_sq);
        
        // 工作空间检查
        double sumL = L1_ + L2_;
        double diffL = std::abs(L1_ - L2_);
        
        constexpr double kWorkspaceEpsilon = 1e-2;
        if (r_sq > sumL * sumL + kWorkspaceEpsilon ||
            r_sq < diffL * diffL - kWorkspaceEpsilon)
        {
            return false;
        }
        
        // 计算可能的解
        double cos_theta2 = (r_sq - L1_ * L1_ - L2_ * L2_) / (2.0 * L1_ * L2_);
        cos_theta2 = std::clamp(cos_theta2, -1.0, 1.0);
        double sin_abs = std::sqrt(std::max(0.0, 1.0 - cos_theta2 * cos_theta2));
        
        // 尝试两种肘部配置
        constexpr int kElbowSigns[] = {-1, 1};
        for (int sign : kElbowSigns)
        {
            double sin_theta2 = sign * sin_abs;
            double theta2 = std::atan2(sin_theta2, cos_theta2);
            
            double k1 = L1_ + L2_ * cos_theta2;
            double k2 = L2_ * sin_theta2;
            double theta1 = std::atan2(y_prime, x_prime) - std::atan2(k2, k1);
            
            theta1 = normalizeAngle(theta1);
            theta2 = normalizeAngle(theta2);
            
            // 严格检查：不使用动态容差，只使用基础容差
            if (isAngleValid(theta1, theta1_min_, theta1_max_, angle_tolerance_) &&
                isAngleValid(theta2, theta2_min_, theta2_max_, angle_tolerance_))
            {
                return true;
            }
        }
        
        return false;
    };

    // 检查点是否在几何可达范围内但角度不可达
    auto isGeometricallyReachableButAngleForbidden = [&](double x, double y) -> bool
    {
        // 先检查是否在几何可达范围内
        Point2D prime_pt = toPrime(x, y);
        double x_prime = prime_pt.x;
        double y_prime = prime_pt.y;
        double r_sq = x_prime * x_prime + y_prime * y_prime;
        double r = std::sqrt(r_sq);
        double sumL = L1_ + L2_;
        double diffL = std::abs(L1_ - L2_);
        
        // 如果不在几何可达范围内，返回false
        constexpr double kWorkspaceEpsilon = 1e-2;
        if (r_sq > sumL * sumL + kWorkspaceEpsilon ||
            r_sq < diffL * diffL - kWorkspaceEpsilon)
        {
            return false;
        }
        
        // 计算所有可能的逆运动学解（不考虑角度限制）
        double cos_theta2 = (r_sq - L1_ * L1_ - L2_ * L2_) / (2.0 * L1_ * L2_);
        cos_theta2 = std::clamp(cos_theta2, -1.0, 1.0);
        double sin_abs = std::sqrt(std::max(0.0, 1.0 - cos_theta2 * cos_theta2));
        
        // 尝试两种肘部配置
        constexpr int kElbowSigns[] = {-1, 1};
        bool hasValidAngleSolution = false;
        
        for (int sign : kElbowSigns)
        {
            double sin_theta2 = sign * sin_abs;
            double theta2 = std::atan2(sin_theta2, cos_theta2);
            
            double k1 = L1_ + L2_ * cos_theta2;
            double k2 = L2_ * sin_theta2;
            double theta1 = std::atan2(y_prime, x_prime) - std::atan2(k2, k1);
            
            theta1 = normalizeAngle(theta1);
            theta2 = normalizeAngle(theta2);
            
            // 检查角度是否在限制范围内（严格检查，不使用容差）
            bool theta1_valid = (theta1 >= theta1_min_) && (theta1 <= theta1_max_);
            bool theta2_valid = (theta2 >= theta2_min_) && (theta2 <= theta2_max_);
            
            if (theta1_valid && theta2_valid)
            {
                hasValidAngleSolution = true;
                break;
            }
        }
        
        // 如果几何可达但没有满足角度限制的解，则标记为角度限制不可达
        return !hasValidAngleSolution;
    };

    QPolygonF outerContour;
    QPolygonF innerContour;
    std::vector<QPointF> outerPts(radial_samples);
    std::vector<QPointF> angleBoundaryPts(radial_samples);
    std::vector<bool> hasAngleForbidden(radial_samples, false);
    WorkspaceBounds bounds{
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::lowest(),
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::lowest()};

    for (int i = 0; i < radial_samples; ++i)
    {
        const double angle = 2.0 * K_PI * static_cast<double>(i) / radial_samples;
        const double dir_x = std::cos(angle);
        const double dir_y = std::sin(angle);

        // --- 寻找该方向的最大可达半径（外轮廓） ---
        double low = 0.0;
        double high = r_max;
        for (int iter = 0; iter < search_iterations; ++iter)
        {
            const double mid = 0.5 * (low + high);
            if (isReachable(dir_x * mid, dir_y * mid))
            {
                low = mid;
            }
            else
            {
                high = mid;
            }
        }
        const double r_outer = low;
        if (r_outer < eps)
        {
            // 该方向不可达，跳过以避免伪点影响轮廓
            continue;
        }

        QPointF outer_pt(dir_x * r_outer, dir_y * r_outer);
        outerContour << outer_pt;
        outerPts[i] = outer_pt;

        bounds.x_min = std::min(bounds.x_min, outer_pt.x());
        bounds.x_max = std::max(bounds.x_max, outer_pt.x());
        bounds.y_min = std::min(bounds.y_min, outer_pt.y());
        bounds.y_max = std::max(bounds.y_max, outer_pt.y());

        // --- 寻找该方向的最小可达半径（内孔轮廓） ---
        // 使用严格判断以确保红色区域（不可达区域）的边界准确
        double r_inner = 0.0;
        if (!isReachableStrict(dir_x * eps, dir_y * eps))
        {
            double inner_low = 0.0;
            double inner_high = r_outer;
            // 增加迭代次数以提高内轮廓边界精度
            const int inner_search_iterations = search_iterations + 6;
            for (int iter = 0; iter < inner_search_iterations; ++iter)
            {
                const double mid = 0.5 * (inner_low + inner_high);
                if (isReachableStrict(dir_x * mid, dir_y * mid))
                {
                    inner_high = mid;
                }
                else
                {
                    inner_low = mid;
                }
            }
            r_inner = inner_high;
            
            // 边界验证和微调：确保找到真正的不可达/可达边界
            // 在边界附近进行精细搜索，确保边界外的点确实不可达
            const double search_precision = (inner_high - inner_low);
            if (search_precision > 1e-6 && r_inner > search_precision)
            {
                // 在边界外侧稍微向外扩展，如果该点仍然不可达，说明边界可能偏小
                double test_r = r_inner - search_precision * 0.5;
                if (test_r > eps && !isReachableStrict(dir_x * test_r, dir_y * test_r))
                {
                    // 边界外的点仍然不可达，说明边界可能偏小
                    // 继续向外搜索，直到找到真正的边界
                    double refine_low = test_r;
                    double refine_high = r_inner;
                    for (int refine_iter = 0; refine_iter < 8; ++refine_iter)
                    {
                        const double refine_mid = 0.5 * (refine_low + refine_high);
                        if (isReachableStrict(dir_x * refine_mid, dir_y * refine_mid))
                        {
                            refine_high = refine_mid;
                        }
                        else
                        {
                            refine_low = refine_mid;
                        }
                    }
                    r_inner = refine_high; // 更新为更准确的边界
                }
            }
        }

        if (r_inner > eps)
        {
            innerContour << QPointF(dir_x * r_inner, dir_y * r_inner);
        }

        // --- 寻找该方向角度限制边界（避免全局网格扫描） ---
        // 若外轮廓点角度可达，则该方向无角度限制禁区
        bool outer_forbidden = isGeometricallyReachableButAngleForbidden(outer_pt.x(), outer_pt.y());
        if (!outer_forbidden)
        {
            continue;
        }

        double lowA = 0.0;
        double highA = r_outer;
        double boundary = 0.0;
        for (int iter = 0; iter < search_iterations; ++iter)
        {
            const double mid = 0.5 * (lowA + highA);
            double x = dir_x * mid;
            double y = dir_y * mid;
            if (isGeometricallyReachableButAngleForbidden(x, y))
            {
                highA = mid;
            }
            else
            {
                lowA = mid;
            }
            boundary = lowA;
        }

        if (boundary > eps && boundary < r_outer - eps)
        {
            hasAngleForbidden[i] = true;
            angleBoundaryPts[i] = QPointF(dir_x * boundary, dir_y * boundary);
        }
    }

    QPainterPath reachablePath;
    if (!outerContour.isEmpty())
    {
        reachablePath.addPolygon(outerContour);
        reachablePath.closeSubpath();
        reachablePath.setFillRule(Qt::OddEvenFill);
        if (!innerContour.isEmpty())
        {
            // 反向添加内孔，OddEven 填充规则会形成镂空
            QPolygonF innerReversed = innerContour;
            std::reverse(innerReversed.begin(), innerReversed.end());
            reachablePath.addPolygon(innerReversed);
        }
    }

    QPainterPath forbiddenPath;
    if (!innerContour.isEmpty())
    {
        forbiddenPath.addPolygon(innerContour);
        forbiddenPath.closeSubpath();
    }

    // 生成角度限制不可达区域路径：按角度条带拼接，避免大规模网格采样
    QPainterPath angleForbiddenPath;
    if (!outerContour.isEmpty())
    {
        for (int i = 0; i < radial_samples; ++i)
        {
            int j = (i + 1) % radial_samples;
            if (hasAngleForbidden[i] && hasAngleForbidden[j])
            {
                QPolygonF band;
                band << angleBoundaryPts[i]
                     << outerPts[i]
                     << outerPts[j]
                     << angleBoundaryPts[j];
                band << angleBoundaryPts[i];
                angleForbiddenPath.addPolygon(band);
            }
            else if (hasAngleForbidden[i])
            {
                // 单侧存在时，至少画出径向线，保证可见
                QPolygonF band;
                band << angleBoundaryPts[i]
                     << outerPts[i];
                angleForbiddenPath.addPolygon(band);
            }
        }
    }

    WorkspaceShape shape;
    shape.bounds = bounds;
    shape.outerContour = std::move(outerContour);
    shape.innerContour = std::move(innerContour);
    shape.reachablePath = std::move(reachablePath);
    shape.forbiddenPath = std::move(forbiddenPath);
    shape.angleForbiddenPath = std::move(angleForbiddenPath);
    return shape;
}

ScaraRobotEnhanced::WorkspaceShape ScaraRobotEnhanced::AngleLimitspaceShape(
    double theta1_current, double theta2_current,
    int radial_samples, int search_iterations) const
{
    // 直接使用最大角度限制版本，不开启日常限制
    return AngleLimitspaceShapeMax(theta1_current, theta2_current,
                                   radial_samples, search_iterations);
}

ScaraRobotEnhanced::WorkspaceShape ScaraRobotEnhanced::AngleLimitspaceShapeMax(
    double theta1_current, double theta2_current,
    int radial_samples, int search_iterations) const
{
    // 根据当前关节2角度判断姿态解："<" 或 ">"
    // theta2 <= 0 对应 "<" 姿态（elbow down，肘部向下）
    // theta2 > 0 对应 ">" 姿态（elbow up，肘部向上）
    const bool isElbowDown = (theta2_current <= 0.0);

    // 计算关节1、关节2的角度极值（MaxJ1 / MaxJ2）
    const double MaxJ1 = std::max(std::abs(theta1_min_), std::abs(theta1_max_));
    const double MaxJ2 = std::max(std::abs(theta2_min_), std::abs(theta2_max_));

    // 根据姿态解设置新的关节2角度限制范围（最大限制）
    double new_theta2_min = 0.0;
    double new_theta2_max = 0.0;

    if (isElbowDown)
    {
        // "<" 姿态：关节2角度范围为 (-MaxJ2, MaxJ1)
        new_theta2_min = -MaxJ2;
        new_theta2_max = MaxJ1;
    }
    else
    {
        // ">" 姿态：关节2角度范围为 (-MaxJ1, MaxJ2)
        new_theta2_min = -MaxJ1;
        new_theta2_max = MaxJ2;
    }

    // 兜底：如果极值出现异常导致范围过小，则退回到原始关节2范围
    if (new_theta2_max - new_theta2_min < 1e-6)
    {
        new_theta2_min = theta2_min_;
        new_theta2_max = theta2_max_;
    }

    // 创建临时机器人对象，使用新的角度限制
    ScaraRobotEnhanced tempRobot(
        L1_, L2_, orientation_,
        theta1_min_, theta1_max_,
        new_theta2_min, new_theta2_max,
        angle_tolerance_, max_angle_delta_,
        nullptr  // 不使用parent，避免信号连接问题
    );
    
    // 调用buildWorkspaceShape计算受限的工作空间
    return tempRobot.buildWorkspaceShape(radial_samples, search_iterations);
}
