#ifndef VISUALCACULATE_H
#define VISUALCACULATE_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

struct AngleCalculationResult
{
    std::string className;
    cv::Point2f center;
    float angle;
    cv::Size2f size;
    cv::RotatedRect rotatedRect;
    bool isValid;

    AngleCalculationResult() : angle(0.0f), isValid(false) {}
};

class VisualCaculate
{
public:
    VisualCaculate();
    ~VisualCaculate();

    AngleCalculationResult ProcessDefectByClass(const cv::Mat& input,
                                                const cv::Rect& boundingBox,
                                                const std::string& className,
                                                float scale = 1.3f);

    std::vector<AngleCalculationResult> ProcessDefects(const cv::Mat& input,
                                                       const std::vector<cv::Rect>& boundingBoxes,
                                                       const std::vector<std::string>& classNames,
                                                       float scale = 1.3f);

    void DrawResults(cv::Mat& image, const std::vector<AngleCalculationResult>& results);

private:
    /**
     * @brief 提取并筛选有效点集 (通用筛选器)
     * 集成了：YOLO框交集筛选 + 相对面积筛选 + 形状(长宽比)筛选
     */
    std::vector<cv::Point> GetFilteredPoints(const cv::Mat& binary, const cv::Rect& localBBox);

    // 策略 A：大物体 (fitLine)
    AngleCalculationResult ComputeLargeObject(const cv::Mat& roi, int offsetX, int offsetY, const cv::Rect& localBBox);

    // 策略 B：小物体 (PCA)
    AngleCalculationResult ComputeSmallObject(const cv::Mat& roi, int offsetX, int offsetY, const cv::Rect& localBBox);

    void NormalizeAndFillResult(AngleCalculationResult& res, cv::RotatedRect box, float overrideAngle = -1000.0f);
};

#endif // VISUALCACULATE_H
