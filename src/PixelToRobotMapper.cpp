#include "PixelToRobotMapper.h"
#include <QFileInfo>
#include <QDir>
#include <cmath>
#include <QDebug>

PixelToRobotAffine PixelToRobotMapper::fitAffineLeastSquares(const QVector<QPointF>& pixelPts,
                                                             const QVector<QPointF>& robotPts,
                                                             QString* report)
{
    PixelToRobotAffine out;
    if (pixelPts.size() != robotPts.size())
    {
        if (report) *report = "像素点数量与机械点数量不一致";
        return out;
    }
    const int n = pixelPts.size();
    if (n < 3)
    {
        if (report) *report = "仿射拟合至少需要3个点";
        return out;
    }

    // 2n x 6
    cv::Mat M(2*n, 6, CV_64F);
    cv::Mat b(2*n, 1, CV_64F);

    for (int i = 0; i < n; ++i)
    {
        const double u = pixelPts[i].x();
        const double v = pixelPts[i].y();
        const double X = robotPts[i].x();
        const double Y = robotPts[i].y();

        // X
        M.at<double>(2*i, 0) = u;
        M.at<double>(2*i, 1) = v;
        M.at<double>(2*i, 2) = 1.0;
        M.at<double>(2*i, 3) = 0.0;
        M.at<double>(2*i, 4) = 0.0;
        M.at<double>(2*i, 5) = 0.0;
        b.at<double>(2*i, 0) = X;

        // Y
        M.at<double>(2*i+1, 0) = 0.0;
        M.at<double>(2*i+1, 1) = 0.0;
        M.at<double>(2*i+1, 2) = 0.0;
        M.at<double>(2*i+1, 3) = u;
        M.at<double>(2*i+1, 4) = v;
        M.at<double>(2*i+1, 5) = 1.0;
        b.at<double>(2*i+1, 0) = Y;
    }

    cv::Mat x; // 6x1
    const bool ok = cv::solve(M, b, x, cv::DECOMP_SVD);
    if (!ok || x.rows != 6 || x.cols != 1)
    {
        if (report) *report = "仿射拟合失败：cv::solve 失败";
        return out;
    }

    out.A = cv::Matx23d(
        x.at<double>(0,0), x.at<double>(1,0), x.at<double>(2,0),
        x.at<double>(3,0), x.at<double>(4,0), x.at<double>(5,0)
        );
    out.valid = true;

    const double meanErr = meanErrorMm(pixelPts, robotPts, out);
    if (report)
        *report = QString("拟合成功：点数=%1，平均残差=%2 mm")
                      .arg(n)
                      .arg(meanErr, 0, 'f', 6);
    return out;
}

double PixelToRobotMapper::meanErrorMm(const QVector<QPointF>& pixelPts,
                                       const QVector<QPointF>& robotPts,
                                       const PixelToRobotAffine& aff)
{
    if (!aff.valid) return std::numeric_limits<double>::infinity();
    if (pixelPts.size() != robotPts.size() || pixelPts.isEmpty())
        return std::numeric_limits<double>::infinity();

    double sum = 0.0;
    const int n = pixelPts.size();
    for (int i = 0; i < n; ++i)
    {
        const QPointF pred = aff.map(pixelPts[i]);
        const double dx = pred.x() - robotPts[i].x();
        const double dy = pred.y() - robotPts[i].y();
        sum += std::sqrt(dx*dx + dy*dy);
    }
    return sum / n;
}

bool PixelToRobotMapper::saveAffineToYaml(const QString& filePath,
                                          const PixelToRobotAffine& aff,
                                          QString* errMsg)
{
    if (!aff.valid)
    {
        if (errMsg) *errMsg = "映射无效，无法保存";
        return false;
    }

    qDebug() << "saveAffineToYaml filePath =" << filePath;

    QDir dir = QFileInfo(filePath).dir();
    if (!dir.exists()) dir.mkpath(".");

    qDebug() << "target dir =" << dir.absolutePath()
             << "exists? =" << dir.exists();

    if (!dir.exists())
    {
        bool ok = dir.mkpath(".");
        qDebug() << "mkpath(.) result =" << ok;
        if (!ok)
        {
            if (errMsg) *errMsg = "目录创建失败：" + dir.absolutePath();
            return false;
        }
    }


    try
    {
        std::string path = filePath.toLocal8Bit().toStdString();
        cv::FileStorage fs(path, cv::FileStorage::WRITE);
        if (!fs.isOpened())
        {
            if (errMsg) *errMsg = "FileStorage 打开失败，路径: " + filePath;
            return false;
        }

        cv::Mat A(2, 3, CV_64F);
        A.at<double>(0,0) = aff.A(0,0);
        A.at<double>(0,1) = aff.A(0,1);
        A.at<double>(0,2) = aff.A(0,2);
        A.at<double>(1,0) = aff.A(1,0);
        A.at<double>(1,1) = aff.A(1,1);
        A.at<double>(1,2) = aff.A(1,2);

        fs << "type" << "affine_2d_pixel_to_robot";
        fs << "A" << A;
        fs.release();
        return true;
    }
    catch (const cv::Exception& e)
    {
        if (errMsg) *errMsg = QString("保存异常: %1").arg(e.what());
        return false;
    }

}

bool PixelToRobotMapper::loadAffineFromYaml(const QString& filePath,
                                            PixelToRobotAffine* aff,
                                            QString* errMsg)
{
    if (!aff)
    {
        if (errMsg) *errMsg = "aff 指针为空";
        return false;
    }

    try
    {
        cv::FileStorage fs(filePath.toStdString(), cv::FileStorage::READ);
        if (!fs.isOpened())
        {
            if (errMsg) *errMsg = "FileStorage 打开失败";
            return false;
        }

        cv::Mat A;
        fs["A"] >> A;
        fs.release();

        if (A.empty() || A.rows != 2 || A.cols != 3 || A.type() != CV_64F)
        {
            // 有些文件存成float，这里做一个转换
            if (!A.empty() && A.rows == 2 && A.cols == 3)
                A.convertTo(A, CV_64F);
            else
            {
                if (errMsg) *errMsg = "文件中不是 2x3 矩阵";
                return false;
            }
        }

        aff->A = cv::Matx23d(
            A.at<double>(0,0), A.at<double>(0,1), A.at<double>(0,2),
            A.at<double>(1,0), A.at<double>(1,1), A.at<double>(1,2)
            );
        aff->valid = true;
        return true;
    }
    catch (const cv::Exception& e)
    {
        if (errMsg) *errMsg = QString("加载异常: %1").arg(e.what());
        return false;
    }
}
