#include "mainwindow.h"
#include <QApplication>
#include <functional>
#include <windows.h>

#include <QVector>
#include <QPointF>
#include <QDebug>

/*
    测试标定用函数
    人为构造一个已知的仿射变换，造9个像素点，用这个公式算出对应的机械点
    检查结果系数是否接近 1.2、0.3、10、-0.5、0.8、20

    保存、读取结果一致：拟合算法没问题、map()的方向和矩阵含义一致、yaml存取正常
*/
void testPixelToRobotMapper()
{
    // 1. 构造已知仿射变换：像素(u, v) -> 机械(X, Y)
    auto pixelToRobotGroundTruth = [](double u, double v) -> QPointF {
        double X = 1.2 * u + 0.3 * v + 10.0;
        double Y = -0.5 * u + 0.8 * v + 20.0;
        return QPointF(X, Y);
    };

    // 2. 构造 9 个像素点（3x3 网格）
    QVector<QPointF> pixelPts;
    QVector<QPointF> robotPts;

    pixelPts << QPointF(0,   0)
             << QPointF(100, 0)
             << QPointF(200, 0)
             << QPointF(0,   100)
             << QPointF(100, 100)
             << QPointF(200, 100)
             << QPointF(0,   200)
             << QPointF(100, 200)
             << QPointF(200, 200);

    for (const QPointF& p : pixelPts)
    {
        robotPts << pixelToRobotGroundTruth(p.x(), p.y());
    }

    // 3. 用你的函数拟合
    QString report;
    PixelToRobotAffine aff =
        PixelToRobotMapper::fitAffineLeastSquares(pixelPts, robotPts, &report);

    qDebug() << "fitAffineLeastSquares report =" << report;
    if (!aff.valid)
    {
        qDebug() << "affine fit failed!";
        return;
    }

    // 打印拟合出来的矩阵
    qDebug() << "Fitted A matrix:";
    qDebug() << aff.A(0,0) << aff.A(0,1) << aff.A(0,2);
    qDebug() << aff.A(1,0) << aff.A(1,1) << aff.A(1,2);

    // 4. 检查与真值是否接近
    auto nearlyEqual = [](double a, double b, double eps = 1e-9) {
        return std::fabs(a - b) < eps;
    };

    bool okParams =
        nearlyEqual(aff.A(0,0), 1.2) &&
        nearlyEqual(aff.A(0,1), 0.3) &&
        nearlyEqual(aff.A(0,2), 10.0) &&
        nearlyEqual(aff.A(1,0), -0.5) &&
        nearlyEqual(aff.A(1,1), 0.8) &&
        nearlyEqual(aff.A(1,2), 20.0);

    qDebug() << "Parameters match ground truth? " << okParams;

    // 再额外测试一个非标定点的映射
    QPointF testPixel(123.0, 45.0);
    QPointF gt = pixelToRobotGroundTruth(testPixel.x(), testPixel.y());
    QPointF pred = aff.map(testPixel);

    qDebug() << "Test pixel =" << testPixel
             << " ground truth robot =" << gt
             << " predicted robot =" << pred;

    // 5. 测试保存与读取
    QString savePath = QCoreApplication::applicationDirPath()
                       + "/CameraParam/PixelCoord/pixel_to_robot_test.yaml";
    QString msg;

    bool saveOk = PixelToRobotMapper::saveAffineToYaml(savePath, aff, &msg);
    qDebug() << "saveAffineToYaml ok? =" << saveOk << ", msg =" << msg
             << ", path =" << savePath;

    PixelToRobotAffine affLoaded;
    QString loadMsg;
    bool loadOk = PixelToRobotMapper::loadAffineFromYaml(savePath, &affLoaded, &loadMsg);
    qDebug() << "loadAffineFromYaml ok? =" << loadOk << ", msg =" << loadMsg;

    if (loadOk)
    {
        qDebug() << "Loaded A matrix:";
        qDebug() << affLoaded.A(0,0) << affLoaded.A(0,1) << affLoaded.A(0,2);
        qDebug() << affLoaded.A(1,0) << affLoaded.A(1,1) << affLoaded.A(1,2);
    }
}

int main(int argc, char *argv[])
{
    // 对于溢出启动器主要方法是在 main 函数里面启动监视器 , 遇到溢出或者未知问题及时记录并截断
    SetUnhandledExceptionFilter(MyUnhandledExceptionFilter);

    /*
     * SetUnhandledExceptionFilter --- 线程异常捕获机制
     * MyUnhandledExceptionFilter  --- 异常捕获之后我们处理的自定义处理过程
    */

    QApplication::setAttribute(Qt::AA_EnableHighDpiScaling); // 启用缩放
    QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);    // 支持高清图标
    qputenv("QT_IM_MODULE", QByteArray("qtvirtualkeyboard"));
    /*
     * qputenv("QT_IM_MODULE", QByteArray("qtvirtualkeyboard"));
     * 启用虚拟键盘功能，如果不启用，部分控件会因为只允许手动特性自动调用微软键盘
     */
    QApplication a(argc, argv);
    MainWindow w;
    w.show();

    testPixelToRobotMapper();   // 测算标定用

    return a.exec();
}
