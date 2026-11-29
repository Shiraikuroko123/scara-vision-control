#include "VisualCaculate.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <cstdio>
#include <sstream>
#include <iomanip>
#include <numeric>

VisualCaculate::VisualCaculate() {}
VisualCaculate::~VisualCaculate() {}

// ---------------------------------------------------------
// 静态辅助：PCA计算
// ---------------------------------------------------------
static float ComputePCAAngle(const std::vector<cv::Point>& points)
{
    if (points.size() < 2) return 0.0f;
    cv::Mat data_pts = cv::Mat(static_cast<int>(points.size()), 2, CV_64FC1);
    for (int i = 0; i < data_pts.rows; ++i) {
        data_pts.at<double>(i, 0) = points[i].x;
        data_pts.at<double>(i, 1) = points[i].y;
    }
    cv::PCA pca_analysis(data_pts, cv::Mat(), cv::PCA::DATA_AS_ROW);
    cv::Point2d eigen_vec(pca_analysis.eigenvectors.at<double>(0, 0),
                          pca_analysis.eigenvectors.at<double>(0, 1));
    return std::atan2(eigen_vec.y, eigen_vec.x) * 180.0f / CV_PI;
}

// ---------------------------------------------------------
// 【新增核心】智能轮廓筛选器
// 实现了：位置过滤、相对面积过滤、形状(长宽比)过滤
// ---------------------------------------------------------
std::vector<cv::Point> VisualCaculate::GetFilteredPoints(const cv::Mat& binary, const cv::Rect& localBBox)
{
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    if (contours.empty()) return {};

    // 1. 初步收集信息，找出最大面积 (主体)
    struct ContourInfo {
        size_t index;
        double area;
        cv::Rect boundingRect;
    };
    std::vector<ContourInfo> validCandidates;
    double maxArea = 0.0;

    for (size_t i = 0; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area < 30) continue; // 忽略极小噪点

        cv::Rect cntRect = cv::boundingRect(contours[i]);

        // 过滤 1: 位置过滤 (必须在 YOLO 框内有投影)
        if ((cntRect & localBBox).area() <= 0) continue;

        if (area > maxArea) maxArea = area;
        validCandidates.push_back({i, area, cntRect});
    }

    if (validCandidates.empty()) return {};

    std::vector<cv::Point> finalPoints;

    // 2. 二次筛选 (面积比例 + 形状)
    for (const auto& info : validCandidates) {
        bool isKeep = false;

        // 条件 A: 它是最大的那个 (主体)
        if (info.area >= maxArea * 0.99) {
            isKeep = true;
        }
        else {
            // 对于非主体部分，进行严格审查

            // 过滤 2: 相对面积过滤
            // 如果面积小于主体的 15%，且形状可疑，则丢弃
            double areaRatio = info.area / maxArea;

            if (areaRatio > 0.15) {
                // 如果面积比较大，哪怕不是最大的，也可能是断裂的主体，保留
                isKeep = true;
            }
            else {
                // 面积很小 (<= 15%)，检查形状
                // 过滤 3: 形状过滤 (Linearity)
                // 计算长宽比。干扰物通常是圆形/方形 (Ratio ~ 1.0)
                // 主体碎片通常也是长条的
                cv::RotatedRect subRect = cv::minAreaRect(contours[info.index]);
                float w = std::max(subRect.size.width, subRect.size.height);
                float h = std::min(subRect.size.width, subRect.size.height);
                float aspectRatio = (h > 0) ? (w / h) : 1.0f;

                // 逻辑: 如果是"方/圆"的 (ratio < 1.8) 且 面积很小，认为是干扰物
                if (aspectRatio > 1.8) {
                    isKeep = true; // 细长条，可能是断裂的管子，保留
                }
                // else: 丢弃 (既小，又圆/方)
            }
        }

        if (isKeep) {
            const auto& cnt = contours[info.index];
            finalPoints.insert(finalPoints.end(), cnt.begin(), cnt.end());
        }
    }

    return finalPoints;
}

// ---------------------------------------------------------
// 核心处理入口 (保持之前的涂黑逻辑)
// ---------------------------------------------------------
AngleCalculationResult VisualCaculate::ProcessDefectByClass(
    const cv::Mat& input,
    const cv::Rect& boundingBox,
    const std::string& className,
    float scale)
{
    AngleCalculationResult result;
    result.className = className;
    result.isValid = false;

    if (input.empty() || boundingBox.width <= 0 || boundingBox.height <= 0) return result;

    // --- ROI 提取与涂黑 ---
    int imgW = input.cols;
    int imgH = input.rows;

    float cx = boundingBox.x + boundingBox.width * 0.5f;
    float cy = boundingBox.y + boundingBox.height * 0.5f;
    float w = boundingBox.width * scale;
    float h = boundingBox.height * scale;

    int x = static_cast<int>(std::max(0.0f, std::min(cx - w * 0.5f, (float)imgW)));
    int y = static_cast<int>(std::max(0.0f, std::min(cy - h * 0.5f, (float)imgH)));
    int width = static_cast<int>(std::min((float)w, (float)imgW - x));
    int height = static_cast<int>(std::min((float)h, (float)imgH - y));

    if (width <= 0 || height <= 0) return result;

    cv::Rect roiRect(x, y, width, height);
    cv::Mat roi = cv::Mat::zeros(roiRect.size(), input.type()); // 全黑背景

    cv::Rect validSrcRect = boundingBox & cv::Rect(0, 0, imgW, imgH);
    cv::Rect validDstRect = validSrcRect;
    validDstRect.x -= roiRect.x;
    validDstRect.y -= roiRect.y;
    validDstRect = validDstRect & cv::Rect(0, 0, roi.cols, roi.rows);

    int copyW = std::min(validSrcRect.width, validDstRect.width);
    int copyH = std::min(validSrcRect.height, validDstRect.height);
    if (copyW > 0 && copyH > 0) {
        validSrcRect.width = copyW; validSrcRect.height = copyH;
        validDstRect.width = copyW; validDstRect.height = copyH;
        input(validSrcRect).copyTo(roi(validDstRect));
    } else {
        return result;
    }

    cv::Rect localBBox = validDstRect;

    // --- 策略分流 ---
    if (className == "defect1") {
        result = ComputeLargeObject(roi, x, y, localBBox);
    } else if (className == "defect2") {
        result = ComputeSmallObject(roi, x, y, localBBox);
    } else {
        result = ComputeSmallObject(roi, x, y, localBBox);
    }

    result.className = className;
    return result;
}

std::vector<AngleCalculationResult> VisualCaculate::ProcessDefects(
    const cv::Mat& input,
    const std::vector<cv::Rect>& boundingBoxes,
    const std::vector<std::string>& classNames,
    float scale)
{
    std::vector<AngleCalculationResult> results;
    if (input.empty() || boundingBoxes.size() != classNames.size()) return results;
    results.reserve(boundingBoxes.size());
    for (size_t i = 0; i < boundingBoxes.size(); ++i) {
        AngleCalculationResult res = ProcessDefectByClass(input, boundingBoxes[i], classNames[i], scale);
        if (res.isValid) results.push_back(res);
    }
    return results;
}

// ---------------------------------------------------------
// 大物体 (fitLine)
// ---------------------------------------------------------
AngleCalculationResult VisualCaculate::ComputeLargeObject(const cv::Mat& roi, int offsetX, int offsetY, const cv::Rect& localBBox)
{
    AngleCalculationResult result;
    cv::Mat gray;
    if (roi.channels() == 3) cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
    else gray = roi;
    cv::GaussianBlur(gray, gray, cv::Size(5, 5), 0);

    cv::Mat binary;
    cv::threshold(gray, binary, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));
    cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);

    // 调用通用筛选器获取纯净点集
    std::vector<cv::Point> allPoints = GetFilteredPoints(binary, localBBox);

    if (allPoints.size() < 5) return result;

    // fitLine 拟合长轴
    cv::Vec4f lineParams;
    cv::fitLine(allPoints, lineParams, cv::DIST_L2, 0, 0.01, 0.01);

    double vx = lineParams[0];
    double vy = lineParams[1];
    float fittedAngle = std::atan2(vy, vx) * 180.0f / CV_PI;

    // 旋转重构矩形
    float angleRad = fittedAngle * CV_PI / 180.0f;
    float cosA = std::cos(-angleRad);
    float sinA = std::sin(-angleRad);

    std::vector<cv::Point2f> rotatedPoints;
    rotatedPoints.reserve(allPoints.size());
    for (const auto& p : allPoints) {
        rotatedPoints.emplace_back(p.x * cosA - p.y * sinA, p.x * sinA + p.y * cosA);
    }

    cv::Rect rRect = cv::boundingRect(rotatedPoints);
    float rCenterX = rRect.x + rRect.width * 0.5f;
    float rCenterY = rRect.y + rRect.height * 0.5f;

    float cosB = std::cos(angleRad);
    float sinB = std::sin(angleRad);
    float originalCenterX = rCenterX * cosB - rCenterY * sinB;
    float originalCenterY = rCenterX * sinB + rCenterY * cosB;

    cv::RotatedRect box(cv::Point2f(originalCenterX, originalCenterY),
                        cv::Size2f(rRect.width, rRect.height), fittedAngle);

    NormalizeAndFillResult(result, box, fittedAngle);
    result.center += cv::Point2f((float)offsetX, (float)offsetY);
    result.rotatedRect.center = result.center;
    result.isValid = true;
    return result;
}

// ---------------------------------------------------------
// 小物体 (PCA)
// ---------------------------------------------------------
AngleCalculationResult VisualCaculate::ComputeSmallObject(const cv::Mat& roi, int offsetX, int offsetY, const cv::Rect& localBBox)
{
    AngleCalculationResult result;
    cv::Mat gray;
    if (roi.channels() == 3) cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
    else gray = roi;
    cv::medianBlur(gray, gray, 5);

    cv::Mat binary;
    cv::threshold(gray, binary, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));
    cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);

    // 调用通用筛选器获取纯净点集
    std::vector<cv::Point> allPoints = GetFilteredPoints(binary, localBBox);

    if (allPoints.empty()) return result;

    std::vector<cv::Point> hull;
    cv::convexHull(allPoints, hull);
    if (hull.size() < 3) return result;

    float pcaAngle = ComputePCAAngle(hull);
    cv::RotatedRect box = cv::minAreaRect(hull);

    NormalizeAndFillResult(result, box, pcaAngle);
    result.center += cv::Point2f((float)offsetX, (float)offsetY);
    result.rotatedRect.center = result.center;
    result.isValid = true;
    return result;
}

// ---------------------------------------------------------
// 归一化
// ---------------------------------------------------------
void VisualCaculate::NormalizeAndFillResult(AngleCalculationResult& res, cv::RotatedRect box, float overrideAngle)
{
    float angle = box.angle;
    cv::Size2f size = box.size;

    if (size.width < size.height) {
        std::swap(size.width, size.height);
        if (overrideAngle <= -999.0f) angle += 90.0f;
    }

    if (overrideAngle > -999.0f) angle = overrideAngle;

    while (angle < 0.0f)    angle += 180.0f;
    while (angle >= 180.0f) angle -= 180.0f;

    res.angle = angle;
    res.size = size;
    res.center = box.center;
    res.rotatedRect = cv::RotatedRect(box.center, size, angle);
}

// ---------------------------------------------------------
// 绘图
// ---------------------------------------------------------
void VisualCaculate::DrawResults(cv::Mat& image, const std::vector<AngleCalculationResult>& results)
{
    if (image.empty() || results.empty()) return;

    for (const auto& result : results)
    {
        if (!result.isValid) continue;
        cv::Point2f vertices[4];
        result.rotatedRect.points(vertices);
        for (int i = 0; i < 4; ++i)
            cv::line(image, vertices[i], vertices[(i + 1) % 4], cv::Scalar(0, 255, 0), 2);

        cv::circle(image, result.center, 5, cv::Scalar(0, 0, 255), -1);

        float angleRad = result.angle * CV_PI / 180.0f;
        float len = result.size.width * 0.5f;
        cv::Point2f endPt(
            result.center.x + len * cos(angleRad),
            result.center.y + len * sin(angleRad)
            );
        cv::line(image, result.center, endPt, cv::Scalar(255, 0, 0), 2);

        std::ostringstream ss;
        ss << result.className << " " << std::fixed << std::setprecision(1) << result.angle << " deg";
        cv::Point2f textPos = result.center;
        textPos.y -= 20;
        cv::putText(image, ss.str(), textPos, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
    }
}
