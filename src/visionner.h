#ifndef VISIONNER_H
#define VISIONNER_H

#include <QObject>
#include <QVector>
#include <QPointF>
#include <QString>
#include <QMap>
#include <QImage>
#include <QElapsedTimer>
#include <opencv2/opencv.hpp>
#include <map>

#define AC_OK 0
#define AC_ERR -1

class Visionner : public QObject
{
    Q_OBJECT

public:
    // 构造函数和析构函数
    explicit Visionner(QObject *parent = nullptr);
    ~Visionner();

    // 九点标定类型枚举
    enum CalibType
    {
        AUTO_CALIB_NINE,
    };

    // 标定配置结构体
    struct CalibConfig
    {
        QVector<QPointF>& points;  // 目标点集引用
        int requiredCount;         // 需要满足的点数
        QString fileName;          // 输出文件名
        QString logMessage;        // 成功日志信息
    };

    // 九点自动标定函数
    int ProcNineAuto();

    // 设置图像
    void setImage(const QImage& image);

    // 获取圆心坐标
    QVector<QPointF> getCircleCenters() const;

    // 清除圆心坐标
    void clearCircleCenters();

    // 检查是否已有9个点
    bool hasNinePoints() const;

    // 保存坐标到文件
    bool saveToFile(const QString& filePath = "");

    // 获取处理后的图像
    cv::Mat getProcessedImage() const;  // Mat格式
    QImage getProcessedQImage() const;  // QImage格式

    // 获取处理后的图像（带标记）
    cv::Mat getProcessedImageWithMarkers() const;

signals:
    // 显示日志信号
    void ShowLog(const QString& message, const QString& color);

    // 处理完成信号
    void processingCompleted(bool success, const QString& message);

    // 检测到圆心信号
    void circleDetected(const QPointF& center, int index);

    // 发送9个像素点
    void ninePixelPointsReady(const QVector<QPointF>& pts);

private:
    // QImage转换为cv::Mat
    cv::Mat QImage2Mat(const QImage& image);

    // QImage转换为HObject（模拟HALCON格式）
    void QImage2HObject(const QImage& image);

    // 使用OpenCV检测圆形
    QVector<cv::Vec3f> detectCirclesWithOpenCV(const cv::Mat& image);

    // 筛选圆形区域
    QVector<cv::Vec3f> filterCircles(const QVector<cv::Vec3f>& circles);

    // 对圆形进行排序（按行和列）
    QVector<cv::Vec3f> sortCircles(const QVector<cv::Vec3f>& circles);

    // 绘制圆形和十字标记
    cv::Mat drawCircles(const cv::Mat& image, const QVector<cv::Vec3f>& circles);

    // 类型和配置的映射表
    const std::map<CalibType, CalibConfig> CALIB_CONFIG_MAP =
        {
            {
                AUTO_CALIB_NINE,
                {
                    m_circlecenter, 9,
                    "autocenter.csv",
                    "九点标定坐标文件写入成功"
                }
            },
        };

private:
    QVector<QPointF> m_circlecenter; // 存储自动化九点标定用的圆心坐标
    QImage* m_image;                 // 当前处理的图像
    cv::Mat m_cvImage;               // OpenCV格式的图像
    cv::Mat m_processedImage;        // 处理后的图像

    // 检测参数
    struct DetectionParams {
        double minDist = 50;         // 圆之间的最小距离
        double dp = 1.0;            // 累加器分辨率
        double param1 = 100;        // Canny边缘检测阈值
        double param2 = 30;         // 圆心检测阈值
        int minRadius = 20;         // 最小半径
        int maxRadius = 100;        // 最大半径
        double minArea = 1000;      // 最小面积
        double maxArea = 1000000;   // 最大面积
        double minCircularity = 0.8; // 最小圆度
    } m_params;
};

#endif // VISIONNER_H
