#include "visionner.h"
#include <QDebug>
#include <QFile>
#include <QTextStream>
#include <QDir>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <algorithm>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <QVector>
#include <QPointF>
#include <QFileInfo>
#include <numeric>

namespace {

struct CircleFitResult {
    cv::Point2d c{0,0};
    double r = 0.0;
    double rmse = 1e18;
    bool ok = false;
};

// Kåsa algebraic fit: x^2 + y^2 + A x + B y + C = 0
static CircleFitResult fitCircleKasa(const std::vector<cv::Point2f>& pts)
{
    CircleFitResult res;
    if (pts.size() < 20) return res;

    cv::Mat1d M((int)pts.size(), 3);
    cv::Mat1d b((int)pts.size(), 1);

    for (int i = 0; i < (int)pts.size(); ++i) {
        const double x = pts[i].x;
        const double y = pts[i].y;
        M(i,0) = x;
        M(i,1) = y;
        M(i,2) = 1.0;
        b(i,0) = -(x*x + y*y);
    }

    cv::Mat1d sol;
    if (!cv::solve(M, b, sol, cv::DECOMP_SVD)) return res;

    const double A = sol(0,0), B = sol(1,0), C = sol(2,0);
    const double cx = -A / 2.0;
    const double cy = -B / 2.0;
    const double r2 = cx*cx + cy*cy - C;
    if (!(r2 > 0.0)) return res;

    const double r = std::sqrt(r2);

    double err2 = 0.0;
    for (const auto& p : pts) {
        const double d = std::hypot((double)p.x - cx, (double)p.y - cy);
        const double e = d - r;
        err2 += e*e;
    }
    const double rmse = std::sqrt(err2 / (double)pts.size());

    res.c = {cx, cy};
    res.r = r;
    res.rmse = rmse;
    res.ok = true;
    return res;
}

static double medianOf(std::vector<double> v)
{
    if (v.empty()) return 0.0;
    const size_t n = v.size();
    std::nth_element(v.begin(), v.begin() + n/2, v.end());
    double med = v[n/2];
    if (n % 2 == 0) {
        auto it = std::max_element(v.begin(), v.begin() + n/2);
        med = (med + *it) / 2.0;
    }
    return med;
}

// 在粗圆附近做精定位：Canny + 选环带点 + 最小二乘拟合 + inlier 再拟合
static bool refineOneCircleRadial(
    const cv::Mat& gray,
    const cv::Vec3f& rough,
    cv::Vec3f& refined,
    int angleStepDeg = 2,        // 2度一步：约180个点
    int radialHalfWidth = 6,     // 以粗半径为中心，向内外各搜6像素
    double gradThreshold = 10.0, // 梯度阈值，太小容易捡到噪声
    double sigma = 1.2,          // 轻微平滑
    int iters = 3,               // 迭代剔除次数
    double inlierK = 2.5         // inlier阈值 = K * MAD
    ){
    if (gray.empty()) return false;

    // 灰度转float，便于插值/梯度
    cv::Mat g;
    gray.convertTo(g, CV_32F);

    if (sigma > 0) cv::GaussianBlur(g, g, cv::Size(0,0), sigma);

    double cx = rough[0], cy = rough[1], r0 = rough[2];
    if (!(r0 > 2.0)) return false;

    auto sampleBilinear = [&](double x, double y)->float {
        // 边界检查
        if (x < 0 || y < 0 || x >= g.cols - 1 || y >= g.rows - 1) return 0.0f;
        int x0 = (int)std::floor(x), y0 = (int)std::floor(y);
        float dx = (float)(x - x0), dy = (float)(y - y0);
        float v00 = g.at<float>(y0,   x0);
        float v10 = g.at<float>(y0,   x0+1);
        float v01 = g.at<float>(y0+1, x0);
        float v11 = g.at<float>(y0+1, x0+1);
        return (1-dx)*(1-dy)*v00 + dx*(1-dy)*v10 + (1-dx)*dy*v01 + dx*dy*v11;
    };

    // 采样径向边缘点
    std::vector<cv::Point2f> pts;
    pts.reserve(360 / angleStepDeg);

    for (int a = 0; a < 360; a += angleStepDeg) {
        double th = a * CV_PI / 180.0;
        double ux = std::cos(th), uy = std::sin(th);

        // 在 [r0 - w, r0 + w] 上找最大梯度（沿半径方向的差分）
        double bestR = -1;
        double bestG = 0;

        for (int k = -radialHalfWidth; k <= radialHalfWidth; ++k) {
            double r = r0 + k;
            double x1 = cx + ux * (r - 1.0);
            double y1 = cy + uy * (r - 1.0);
            double x2 = cx + ux * (r + 1.0);
            double y2 = cy + uy * (r + 1.0);

            float v1 = sampleBilinear(x1, y1);
            float v2 = sampleBilinear(x2, y2);
            double grad = std::abs((double)v2 - (double)v1);

            if (grad > bestG) {
                bestG = grad;
                bestR = r;
            }
        }

        if (bestR < 0 || bestG < gradThreshold) continue;

        // 亚像素细化：在 bestR 附近做抛物线插值（用3点梯度）
        auto gradAt = [&](double r)->double {
            double x1 = cx + ux * (r - 1.0);
            double y1 = cy + uy * (r - 1.0);
            double x2 = cx + ux * (r + 1.0);
            double y2 = cy + uy * (r + 1.0);
            float v1 = sampleBilinear(x1, y1);
            float v2 = sampleBilinear(x2, y2);
            return std::abs((double)v2 - (double)v1);
        };

        double gL = gradAt(bestR - 1.0);
        double gC = gradAt(bestR);
        double gR = gradAt(bestR + 1.0);

        // 抛物线顶点偏移：delta = (gL - gR) / (2*(gL - 2gC + gR))
        double denom = 2.0 * (gL - 2.0*gC + gR);
        double delta = 0.0;
        if (std::abs(denom) > 1e-9) {
            delta = (gL - gR) / denom;
            if (delta < -1.0) delta = -1.0;
            if (delta >  1.0) delta =  1.0;
        }

        double rSub = bestR + delta;
        double px = cx + ux * rSub;
        double py = cy + uy * rSub;

        if (px >= 1 && py >= 1 && px < g.cols-2 && py < g.rows-2)
            pts.emplace_back((float)px, (float)py);
    }

    if (pts.size() < 60) return false;

    // 迭代拟合 + 鲁棒剔除（MAD）
    auto fitOnce = [&](const std::vector<cv::Point2f>& p)->CircleFitResult {
        return fitCircleKasa(p);
    };

    std::vector<cv::Point2f> cur = pts;
    CircleFitResult fit;

    for (int it = 0; it < iters; ++it) {
        fit = fitOnce(cur);
        if (!fit.ok) return false;

        // 计算残差
        std::vector<double> resids;
        resids.reserve(cur.size());
        for (auto& p : cur) {
            double d = std::hypot((double)p.x - fit.c.x, (double)p.y - fit.c.y);
            resids.push_back(std::abs(d - fit.r));
        }

        // MAD: median(|ri - median(r)|)；这里直接对 resids 取中位数近似也够用
        double med = medianOf(resids);
        double thr = std::max(1.0, inlierK * med);

        std::vector<cv::Point2f> next;
        next.reserve(cur.size());
        for (size_t i = 0; i < cur.size(); ++i) {
            if (resids[i] <= thr) next.push_back(cur[i]);
        }

        if (next.size() < 50) break;        // 避免剔太狠
        if (next.size() == cur.size()) break; // 已收敛
        cur.swap(next);
    }

    if (!fit.ok) return false;

    refined = cv::Vec3f((float)fit.c.x, (float)fit.c.y, (float)fit.r);
    return true;
};

} // namespace

Visionner::Visionner(QObject *parent)
    : QObject{parent}
    , m_image(nullptr)
{
    // 初始化参数
    m_params.minDist = 50;
    m_params.dp = 1.0;
    m_params.param1 = 100;
    m_params.param2 = 30;
    m_params.minRadius = 20;
    m_params.maxRadius = 100;
    m_params.minArea = 1000;
    m_params.maxArea = 1000000;
    m_params.minCircularity = 0.8;

    qDebug() << "Visionner初始化完成";
}

Visionner::~Visionner()
{
    if (m_image)
    {
        delete m_image;
        m_image = nullptr;
    }
    qDebug() << "Visionner析构完成";
}

int Visionner::ProcNineAuto()
{
    QElapsedTimer timer;
    timer.start();

    if (!m_circlecenter.isEmpty()) {
        m_circlecenter.clear();
        emit ShowLog("已清空之前的圆心坐标", "blue");
    }

    if (!m_image || m_image->isNull()) {
        emit ShowLog("错误：图像为空，请先设置图像", "red");
        emit processingCompleted(false, "图像为空");
        return AC_ERR;
    }

    m_cvImage = QImage2Mat(*m_image);
    if (m_cvImage.empty()) {
        emit ShowLog("错误：无法转换图像格式", "red");
        emit processingCompleted(false, "图像转换失败");
        return AC_ERR;
    }

    emit ShowLog("开始检测圆形", "black");

    try
    {
        QVector<cv::Vec3f> circles = detectCirclesWithOpenCV(m_cvImage);

        if (circles.isEmpty()) {
            emit ShowLog("未检测到任何圆形", "red");
            emit processingCompleted(false, "未检测到圆形");
            return -1;
        }
        emit ShowLog(QString("初步检测到 %1 个圆形").arg(circles.size()), "blue");

        QVector<cv::Vec3f> filteredCircles = filterCircles(circles);
        if (filteredCircles.isEmpty()) {
            emit ShowLog("筛选后未发现符合条件的圆形", "red");
            emit processingCompleted(false, "未找到符合条件的圆形");
            return -1;
        }
        emit ShowLog(QString("筛选后得到 %1 个圆形").arg(filteredCircles.size()), "blue");

        if (filteredCircles.size() < 9) {
            emit ShowLog(QString("只找到 %1 个圆形，需要9个圆形").arg(filteredCircles.size()), "red");
            emit processingCompleted(false, QString("只找到 %1 个圆形，需要9个").arg(filteredCircles.size()));
            return -1;
        }

        // 多于9个：更稳的选择——按“接近半径中位数”排序取9个
        if (filteredCircles.size() > 9) {
            std::vector<double> rs;
            rs.reserve(filteredCircles.size());
            for (const auto& c : filteredCircles) rs.push_back((double)c[2]);
            const double medR = medianOf(rs);

            QVector<std::pair<double, cv::Vec3f>> diffs;
            diffs.reserve(filteredCircles.size());
            for (const auto& c : filteredCircles) {
                const double diff = std::abs((double)c[2] - medR);
                diffs.append({diff, c});
            }

            std::sort(diffs.begin(), diffs.end(),
                      [](const auto& a, const auto& b) { return a.first < b.first; });

            filteredCircles.clear();
            for (int i = 0; i < 9 && i < diffs.size(); ++i) {
                filteredCircles.append(diffs[i].second);
            }

            emit ShowLog(QString("找到多于9个圆形，已按半径中位数筛选为 %1 个").arg(filteredCircles.size()), "blue");
        }

        // 排序（按行列）
        filteredCircles = sortCircles(filteredCircles);

        // 存储圆心坐标（全程 double，不截断）
        for (int i = 0; i < filteredCircles.size(); ++i)
        {
            const cv::Vec3f& circle = filteredCircles[i];

            const double x = (double)circle[0];  // 列
            const double y = (double)circle[1];  // 行
            const double radius = (double)circle[2];

            QPointF point(x, y);
            m_circlecenter.append(point);

            // 日志可以格式化，但不要改内部值
            QString logMsg = QString("圆心坐标: (%1, %2), 半径: %3")
                                 .arg(QString::number(x, 'f', 6))
                                 .arg(QString::number(y, 'f', 6))
                                 .arg(QString::number(radius, 'f', 6));
            emit ShowLog(logMsg, "blue");

            emit circleDetected(point, i);
        }

        emit ninePixelPointsReady(m_circlecenter);

        m_processedImage = drawCircles(m_cvImage, filteredCircles);

        // 保存结果
        QDir appDir = QCoreApplication::applicationDirPath();
        QString coordPath = appDir.filePath("CameraParam/PixelCoord/autocenter.csv");

        QDir dir = QFileInfo(coordPath).dir();
        if (!dir.exists()) dir.mkpath(".");

        const bool saveSuccess = saveToFile(coordPath); //

        if (saveSuccess) {
            const qint64 elapsed = timer.elapsed();
            emit ShowLog(QString("自动化标定完成，耗时 %1 毫秒").arg(elapsed), "black");
            emit ShowLog("九点标定坐标文件写入成功", "black");
            emit processingCompleted(true, "九点标定完成");
            return 0;
        } else {
            emit ShowLog("保存坐标文件失败11", "red");
            emit processingCompleted(false, "保存文件失败");
            return -1;
        }
    }
    catch (const cv::Exception& e)
    {
        QString errorMsg = QString("OpenCV异常: %1").arg(e.what());
        emit ShowLog(errorMsg, "red");
        emit processingCompleted(false, errorMsg);
        return -1;
    }
    catch (const std::exception& e)
    {
        QString errorMsg = QString("异常: %1").arg(e.what());
        emit ShowLog(errorMsg, "red");
        emit processingCompleted(false, errorMsg);
        return -1;
    }
}

void Visionner::setImage(const QImage& image)
{
    if (m_image)
    {
        delete m_image;
    }
    m_image = new QImage(image);

    // 清空之前的处理结果
    m_cvImage.release();
    m_processedImage.release();

    emit ShowLog("图像已设置", "black");
}

QVector<QPointF> Visionner::getCircleCenters() const
{
    return m_circlecenter;
}

void Visionner::clearCircleCenters()
{
    m_circlecenter.clear();
    emit ShowLog("已清除所有圆心坐标", "blue");
}

bool Visionner::hasNinePoints() const
{
    return m_circlecenter.size() == 9;
}

bool Visionner::saveToFile(const QString& filePath)
{
    if (m_circlecenter.size() < 9) return false;

    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        return false;
    }

    QTextStream out(&file);
    out.setCodec("UTF-8");

    // 可选表头
    out << "index,x,y\n";

    for (int i = 0; i < m_circlecenter.size(); ++i)
    {
        const double x = m_circlecenter[i].x();
        const double y = m_circlecenter[i].y();

        // 只在写文件时保留3位小数（四舍五入由 QString::number 负责表现层）
        out << i << ","
            << QString::number(x, 'f', 3) << ","
            << QString::number(y, 'f', 3) << "\n";
    }

    file.close();
    return true;
}

cv::Mat Visionner::QImage2Mat(const QImage& image)
{
    cv::Mat mat;

    switch (image.format())
    {
        case QImage::Format_RGB32:
        case QImage::Format_ARGB32:
        case QImage::Format_ARGB32_Premultiplied:
            {
                mat = cv::Mat(image.height(), image.width(), CV_8UC4,
                              const_cast<uchar*>(image.bits()),
                              static_cast<size_t>(image.bytesPerLine()));

                // 转换BGR到RGB
                cv::cvtColor(mat, mat, cv::COLOR_BGRA2BGR);
                break;
            }
        case QImage::Format_RGB888:
            {
                mat = cv::Mat(image.height(), image.width(), CV_8UC3,
                              const_cast<uchar*>(image.bits()),
                              static_cast<size_t>(image.bytesPerLine()));

                // RGB到BGR
                cv::cvtColor(mat, mat, cv::COLOR_RGB2BGR);
                break;
            }
        case QImage::Format_Grayscale8:
        {
            mat = cv::Mat(image.height(), image.width(), CV_8UC1,
                          const_cast<uchar*>(image.bits()),
                          static_cast<size_t>(image.bytesPerLine()));
            break;
        }
        default:
            // 转换为RGB格式
            QImage converted = image.convertToFormat(QImage::Format_RGB888);
            mat = cv::Mat(converted.height(), converted.width(), CV_8UC3,
                          const_cast<uchar*>(converted.bits()),
                          static_cast<size_t>(converted.bytesPerLine()));
            cv::cvtColor(mat, mat, cv::COLOR_RGB2BGR);
            break;
    }

    return mat.clone(); // 返回深拷贝
}

void Visionner::QImage2HObject(const QImage& image)
{
    // 这个函数是为了保持与原有HALCON代码的兼容性
    // 实际上我们直接使用OpenCV的cv::Mat
    m_cvImage = QImage2Mat(image);
}

QVector<cv::Vec3f> Visionner::detectCirclesWithOpenCV(const cv::Mat& image)
{
    QVector<cv::Vec3f> circles;
    if (image.empty()) return circles;

    // 1) 灰度
    cv::Mat gray;
    if (image.channels() == 3) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    else if (image.channels() == 4) cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
    else gray = image.clone();

    // 2) 轻微平滑（可选）
    cv::GaussianBlur(gray, gray, cv::Size(5,5), 1.0);

    // 3) 二值化：黑圆为前景
    cv::Mat bin;
    cv::threshold(gray, bin, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);

    // 4) 可选形态学：去掉小毛刺（一般你的图不需要）
    // cv::morphologyEx(bin, bin, cv::MORPH_OPEN,
    //                  cv::getStructuringElement(cv::MORPH_ELLIPSE, {3,3}));

    // 5) 找外轮廓
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    // 6) 遍历轮廓，过滤并拟合
    circles.reserve((int)contours.size());

    for (const auto& cnt : contours)
    {
        if (cnt.size() < 80) continue; // 太小的噪声剔除（根据分辨率可调）

        // 面积过滤（根据你图中圆大小可调）
        const double area = cv::contourArea(cnt);
        if (area < 200.0) continue;

        // 粗圆：最小外接圆
        cv::Point2f c0;
        float r0 = 0.f;
        cv::minEnclosingCircle(cnt, c0, r0);
        if (r0 < 3.0f) continue;

        // 用轮廓点做拟合（更准）
        std::vector<cv::Point2f> pts;
        pts.reserve(cnt.size());

        for (const auto& p : cnt) {
            pts.emplace_back((float)p.x, (float)p.y);
        }

        // 先Kåsa拟合
        CircleFitResult fit = fitCircleKasa(pts);
        if (!fit.ok) {
            circles.append(cv::Vec3f(c0.x, c0.y, r0));
            continue;
        }

        // 迭代剔除离群点（鲁棒性更强，避免局部锯齿/缺口）
        std::vector<cv::Point2f> cur = pts;
        for (int it = 0; it < 3; ++it) {
            // 计算残差
            std::vector<double> res;
            res.reserve(cur.size());
            for (auto& p : cur) {
                double d = std::hypot((double)p.x - fit.c.x, (double)p.y - fit.c.y);
                res.push_back(std::abs(d - fit.r));
            }
            double med = medianOf(res);
            double thr = std::max(1.0, 2.5 * med);

            std::vector<cv::Point2f> next;
            next.reserve(cur.size());
            for (size_t i = 0; i < cur.size(); ++i) {
                if (res[i] <= thr) next.push_back(cur[i]);
            }
            if (next.size() < 80 || next.size() == cur.size()) break;

            cur.swap(next);
            CircleFitResult fit2 = fitCircleKasa(cur);
            if (fit2.ok) fit = fit2;
        }

        circles.append(cv::Vec3f((float)fit.c.x, (float)fit.c.y, (float)fit.r));
    }

    return circles;
}

QVector<cv::Vec3f> Visionner::filterCircles(const QVector<cv::Vec3f>& circles)
{
    QVector<cv::Vec3f> filtered;

    // 转换为灰度图像以进行轮廓分析
    cv::Mat gray;
    if (m_cvImage.channels() == 3)
    {
        cv::cvtColor(m_cvImage, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = m_cvImage.clone();
    }

    // 阈值化
    cv::Mat binary;
    cv::threshold(gray, binary, 0, 60, cv::THRESH_BINARY);

    // 查找轮廓
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(binary, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    // 对每个检测到的圆，找到对应的轮廓
    for (const auto& circle : circles)
    {
        float x = circle[0];
        float y = circle[1];
        float radius = circle[2];

        // 计算面积
        double area = CV_PI * radius * radius;

        // 检查面积范围
        if (area < m_params.minArea || area > m_params.maxArea)
        {
            continue;
        }

        // 查找包含该点的轮廓
        cv::Point circleCenter(static_cast<int>(x), static_cast<int>(y));
        int contourIndex = -1;

        for (size_t i = 0; i < contours.size(); i++)
        {
            double dist = cv::pointPolygonTest(contours[i], circleCenter, true);
            if (dist >= -radius)
            { // 点在轮廓内部或边缘
                contourIndex = static_cast<int>(i);
                break;
            }
        }

        if (contourIndex >= 0)
        {
            // 计算圆度
            const auto& contour = contours[contourIndex];
            double contourArea = cv::contourArea(contour);
            cv::RotatedRect minRect = cv::minAreaRect(contour);
            double rectArea = minRect.size.width * minRect.size.height;

            // 圆度 = 轮廓面积 / 最小外接矩形面积
            double circularity = contourArea / rectArea;

            // 检查圆度
            if (circularity >= m_params.minCircularity)
            {
                filtered.append(circle);
            }
        }
    }

    return filtered;
}

QVector<cv::Vec3f> Visionner::sortCircles(const QVector<cv::Vec3f>& circles)
{
    if (circles.size() != 9)
    {
        return circles;
    }

    QVector<cv::Vec3f> sorted = circles;

    // 按y坐标（行）排序
    std::sort(sorted.begin(), sorted.end(),
              [](const cv::Vec3f& a, const cv::Vec3f& b) {
                  return a[1] < b[1]; // 按y坐标排序
              });

    // 假设是3x3网格，将前3个作为第一行，中间3个作为第二行，最后3个作为第三行
    // 对每一行按x坐标排序
    for (int row = 0; row < 3; row++)
    {
        int startIdx = row * 3;
        int endIdx = startIdx + 3;

        std::sort(sorted.begin() + startIdx, sorted.begin() + endIdx,
                  [](const cv::Vec3f& a, const cv::Vec3f& b) {
                      return a[0] < b[0]; // 按x坐标排序
                  });
    }

    return sorted;
}

cv::Mat Visionner::drawCircles(const cv::Mat& image, const QVector<cv::Vec3f>& circles)
{
    cv::Mat result = image.clone();

    for (int i = 0; i < circles.size(); i++)
    {
        const cv::Vec3f& circle = circles[i];
        cv::Point center(static_cast<int>(circle[0]), static_cast<int>(circle[1]));
        int radius = static_cast<int>(circle[2]);

        // 绘制圆形轮廓
        cv::circle(result, center, radius, cv::Scalar(0, 0, 255), 1);

        // 绘制圆心
        cv::circle(result, center, 3, cv::Scalar(0, 255, 0), -1);

        // 绘制十字标记
        int crossSize = 10;
        cv::line(result,
                 cv::Point(center.x - crossSize, center.y),
                 cv::Point(center.x + crossSize, center.y),
                 cv::Scalar(255, 0, 0), 1);
        cv::line(result,
                 cv::Point(center.x, center.y - crossSize),
                 cv::Point(center.x, center.y + crossSize),
                 cv::Scalar(255, 0, 0), 1);

        // 标记序号
        cv::putText(result, std::to_string(i + 1),
                    cv::Point(center.x - 10, center.y - 10),
                    cv::FONT_HERSHEY_SIMPLEX, 5.0, cv::Scalar(255, 255, 0), 10);
    }

    return result;
}

cv::Mat Visionner::getProcessedImage() const
{
    return m_processedImage.clone(); // 返回深拷贝
}

QImage Visionner::getProcessedQImage() const
{
    if (m_processedImage.empty())
    {
        return QImage();
    }

    try
    {
        if (m_processedImage.channels() == 3)
        {
            // BGR转RGB
            cv::Mat rgb;
            cv::cvtColor(m_processedImage, rgb, cv::COLOR_BGR2RGB);

            // 确保数据连续
            if (!rgb.isContinuous())
            {
                rgb = rgb.clone();
            }

            QImage qimage((const uchar*)rgb.data, rgb.cols, rgb.rows,
                          static_cast<int>(rgb.step), QImage::Format_RGB888);
            return qimage.copy();
        }
        else if (m_processedImage.channels() == 1)
        {
            // 灰度图像
            cv::Mat temp = m_processedImage;
            if (!temp.isContinuous())
            {
                temp = temp.clone();
            }

            QImage qimage((const uchar*)temp.data, temp.cols, temp.rows,
                          static_cast<int>(temp.step), QImage::Format_Grayscale8);
            return qimage.copy();
        }
        else
        {
            return QImage();
        }
    }
    catch (const std::exception& e)
    {
        qDebug() << "Visionner::getProcessedQImage error:" << e.what();
        return QImage();
    }
}

cv::Mat Visionner::getProcessedImageWithMarkers() const
{
    if (m_processedImage.empty())
    {
        return cv::Mat();
    }

    return m_processedImage.clone(); // 返回深拷贝
}
