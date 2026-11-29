#pragma once
#include <QPointF>
#include <QVector>
#include <QString>
#include <opencv2/core.hpp>

struct PixelToRobotAffine
{
    // X = a11*u + a12*v + a13
    // Y = a21*u + a22*v + a23
    cv::Matx23d A = cv::Matx23d::zeros();
    bool valid = false;

    QPointF map(const QPointF& px) const
    {
        if (!valid) return QPointF();
        const double u = px.x();
        const double v = px.y();
        const double X = A(0,0)*u + A(0,1)*v + A(0,2);
        const double Y = A(1,0)*u + A(1,1)*v + A(1,2);
        return QPointF(X, Y);
    }
};

class PixelToRobotMapper
{
public:
    static PixelToRobotAffine fitAffineLeastSquares(const QVector<QPointF>& pixelPts,
                                                    const QVector<QPointF>& robotPts,
                                                    QString* report = nullptr);

    static double meanErrorMm(const QVector<QPointF>& pixelPts,
                              const QVector<QPointF>& robotPts,
                              const PixelToRobotAffine& aff);

    // 保存有效的映射的yaml文件
    static bool saveAffineToYaml(const QString& filePath,
                                 const PixelToRobotAffine& aff,
                                 QString* errMsg = nullptr);

    // 加载yaml文件
    static bool loadAffineFromYaml(const QString& filePath,
                                   PixelToRobotAffine* aff,
                                   QString* errMsg = nullptr);
};
