#include "blockdialog.h"
#include <QGroupBox>
#include <QDebug>
#define _USE_MATH_DEFINES
#include <cmath>

BlockDialog::BlockDialog(QWidget *parent)
    : QDialog(parent)
    , m_hasPoint1(false)
    , m_hasPoint2(false)
    , m_hasPoint3(false)
    , m_waitingForPoint1(false)
    , m_waitingForPoint2(false)
    , m_waitingForPoint3(false)
    , m_circleRadius(0.0)
    , m_hasValidCircles(false)
{
    setupUI();
    setWindowTitle("障碍物屏蔽设置");
    setModal(true);
    resize(400, 350);
}

BlockDialog::~BlockDialog()
{
}

void BlockDialog::setupUI()
{
    QVBoxLayout *mainLayout = new QVBoxLayout(this);

    // 点位获取分组
    QGroupBox *pointGroup = new QGroupBox("点位获取", this);
    QVBoxLayout *pointLayout = new QVBoxLayout(pointGroup);

    // 第一个点
    QHBoxLayout *point1Layout = new QHBoxLayout();
    m_btnGetPoint1 = new QPushButton("获取第一点", this);
    m_labelPoint1 = new QLabel("未设置", this);
    m_labelPoint1->setMinimumWidth(200);
    point1Layout->addWidget(m_btnGetPoint1);
    point1Layout->addWidget(m_labelPoint1);
    pointLayout->addLayout(point1Layout);

    // 第二个点
    QHBoxLayout *point2Layout = new QHBoxLayout();
    m_btnGetPoint2 = new QPushButton("获取第二点", this);
    m_labelPoint2 = new QLabel("未设置", this);
    m_labelPoint2->setMinimumWidth(200);
    point2Layout->addWidget(m_btnGetPoint2);
    point2Layout->addWidget(m_labelPoint2);
    pointLayout->addLayout(point2Layout);

    // 第三个点
    QHBoxLayout *point3Layout = new QHBoxLayout();
    m_btnGetPoint3 = new QPushButton("获取第三点", this);
    m_labelPoint3 = new QLabel("未设置", this);
    m_labelPoint3->setMinimumWidth(200);
    point3Layout->addWidget(m_btnGetPoint3);
    point3Layout->addWidget(m_labelPoint3);
    pointLayout->addLayout(point3Layout);

    mainLayout->addWidget(pointGroup);

    // 计算按钮
    m_btnCalculate = new QPushButton("计算", this);
    m_btnCalculate->setEnabled(false);
    mainLayout->addWidget(m_btnCalculate);

    // 结果显示
    QGroupBox *resultGroup = new QGroupBox("计算结果", this);
    QVBoxLayout *resultLayout = new QVBoxLayout(resultGroup);
    m_labelResult = new QLabel("未计算", this);
    m_labelResult->setWordWrap(true);
    resultLayout->addWidget(m_labelResult);
    mainLayout->addWidget(resultGroup);

    // 底部按钮
    QHBoxLayout *buttonLayout = new QHBoxLayout();
    m_btnConfirm = new QPushButton("确定", this);
    m_btnCancel = new QPushButton("取消", this);
    m_btnConfirm->setEnabled(false);
    buttonLayout->addStretch();
    buttonLayout->addWidget(m_btnConfirm);
    buttonLayout->addWidget(m_btnCancel);
    mainLayout->addLayout(buttonLayout);

    // 连接信号槽
    connect(m_btnGetPoint1, &QPushButton::clicked, this, &BlockDialog::onGetPoint1Clicked);
    connect(m_btnGetPoint2, &QPushButton::clicked, this, &BlockDialog::onGetPoint2Clicked);
    connect(m_btnGetPoint3, &QPushButton::clicked, this, &BlockDialog::onGetPoint3Clicked);
    connect(m_btnCalculate, &QPushButton::clicked, this, &BlockDialog::onCalculateClicked);
    connect(m_btnConfirm, &QPushButton::clicked, this, &QDialog::accept);
    connect(m_btnCancel, &QPushButton::clicked, this, &QDialog::reject);
}

void BlockDialog::onGetPoint1Clicked()
{
    m_waitingForPoint1 = true;
    m_waitingForPoint2 = false;
    m_waitingForPoint3 = false;
    m_btnGetPoint1->setText("等待获取...");
    m_btnGetPoint1->setEnabled(false);
    emit requestCurrentPosition();
}

void BlockDialog::onGetPoint2Clicked()
{
    m_waitingForPoint2 = true;
    m_waitingForPoint1 = false;
    m_waitingForPoint3 = false;
    m_btnGetPoint2->setText("等待获取...");
    m_btnGetPoint2->setEnabled(false);
    emit requestCurrentPosition();
}

void BlockDialog::onGetPoint3Clicked()
{
    m_waitingForPoint3 = true;
    m_waitingForPoint1 = false;
    m_waitingForPoint2 = false;
    m_btnGetPoint3->setText("等待获取...");
    m_btnGetPoint3->setEnabled(false);
    emit requestCurrentPosition();
}

void BlockDialog::setCurrentPosition(double x, double y)
{
    if (m_waitingForPoint1)
    {
        m_point1 = QPointF(x, y);
        m_hasPoint1 = true;
        m_labelPoint1->setText(QString("点1: X:%1, Y:%2").arg(x).arg(y));
        m_btnGetPoint1->setText("获取第一点");
        m_btnGetPoint1->setEnabled(true);
        m_waitingForPoint1 = false;
    }
    else if (m_waitingForPoint2)
    {
        m_point2 = QPointF(x, y);
        m_hasPoint2 = true;
        m_labelPoint2->setText(QString("点2: X:%1, Y:%2").arg(x).arg(y));
        m_btnGetPoint2->setText("获取第二点");
        m_btnGetPoint2->setEnabled(true);
        m_waitingForPoint2 = false;
    }
    else if (m_waitingForPoint3)
    {
        m_point3 = QPointF(x, y);
        m_hasPoint3 = true;
        m_labelPoint3->setText(QString("点3: X:%1, Y:%2").arg(x).arg(y));
        m_btnGetPoint3->setText("获取第三点");
        m_btnGetPoint3->setEnabled(true);
        m_waitingForPoint3 = false;
    }

    // 检查是否可以计算
    if (m_hasPoint1 && m_hasPoint2 && m_hasPoint3)
    {
        m_btnCalculate->setEnabled(true);
    }
}

void BlockDialog::onCalculateClicked()
{
    calculateCircles();
}

void BlockDialog::calculateCircles()
{
    if (!m_hasPoint1 || !m_hasPoint2 || !m_hasPoint3)
    {
        m_labelResult->setText("错误：缺少点位数据");
        return;
    }

    double x1 = m_point1.x();
    double y1 = m_point1.y();
    double x2 = m_point2.x();
    double y2 = m_point2.y();
    double x3 = m_point3.x();
    double y3 = m_point3.y();

    // 计算点1到点2的向量
    double dx12 = x2 - x1;
    double dy12 = y2 - y1;
    double length12 = std::sqrt(dx12 * dx12 + dy12 * dy12);

    if (length12 < 1e-6)
    {
        m_labelResult->setText("错误：点1和点2重合");
        m_hasValidCircles = false;
        return;
    }

    // 归一化点1到点2的方向向量
    double ux = dx12 / length12;
    double uy = dy12 / length12;

    // 计算45度角的三角函数值
    double cos45 = std::cos(m_PI / 4.0);  // cos(45°) = √2/2
    double sin45 = std::sin(m_PI / 4.0);  // sin(45°) = √2/2

    // 从点2出发，顺时针旋转45度（向下方）
    // 顺时针旋转公式：(x', y') = (cos(-θ)*x - sin(-θ)*y, sin(-θ)*x + cos(-θ)*y)
    // 即：(x', y') = (cos(θ)*x + sin(θ)*y, -sin(θ)*x + cos(θ)*y)
    double ray2_x = cos45 * ux + sin45 * uy;
    double ray2_y = -sin45 * ux + cos45 * uy;

    // 从点1出发，逆时针旋转45度（向下方）
    // 逆时针旋转公式：(x', y') = (cos(θ)*x - sin(θ)*y, sin(θ)*x + cos(θ)*y)
    double ray1_x = cos45 * ux - sin45 * uy;
    double ray1_y = sin45 * ux + cos45 * uy;

    // 射线1: P1 + t * ray1 = (x1 + t * ray1_x, y1 + t * ray1_y)
    // 射线2: P2 + s * ray2 = (x2 + s * ray2_x, y2 + s * ray2_y)
    // 求交点：x1 + t * ray1_x = x2 + s * ray2_x
    //         y1 + t * ray1_y = y2 + s * ray2_y

    // 转换为矩阵形式求解：
    // ray1_x * t - ray2_x * s = x2 - x1
    // ray1_y * t - ray2_y * s = y2 - y1

    double det = ray1_x * (-ray2_y) - ray1_y * (-ray2_x);

    if (std::abs(det) < 1e-6)
    {
        m_labelResult->setText("错误：射线平行，无法计算交点");
        m_hasValidCircles = false;
        return;
    }

    double t = ((x2 - x1) * (-ray2_y) - (y2 - y1) * (-ray2_x)) / det;

    // 计算圆心坐标
    double centerX = x1 + t * ray1_x;
    double centerY = y1 + t * ray1_y;

    // 设置圆心1
    m_circleCenter1 = QPointF(centerX, centerY);

    // 计算半径：从第三点到圆心的距离
    double dx3c = centerX - x3;
    double dy3c = centerY - y3;
    m_circleRadius = std::sqrt(dx3c * dx3c + dy3c * dy3c);
    
    // 圆心2（镜像侧）：关于Y轴镜像
    m_circleCenter2 = QPointF(-m_circleCenter1.x(), m_circleCenter1.y());

    m_hasValidCircles = true;

    // 计算点3到圆心的距离（用于显示）
    double dist3ToCenter = m_circleRadius;
    
    // 显示结果
    QString result = QString(
        "圆心1: (%1, %2)\n"
        "圆心2: (%3, %4)\n"
        "半径: %5\n"
        "点1到点2距离: %6\n"
        "点3到圆心距离: %7"
    ).arg(m_circleCenter1.x(), 0, 'f', 2)
     .arg(m_circleCenter1.y(), 0, 'f', 2)
     .arg(m_circleCenter2.x(), 0, 'f', 2)
     .arg(m_circleCenter2.y(), 0, 'f', 2)
     .arg(m_circleRadius, 0, 'f', 2)
     .arg(length12, 0, 'f', 2)
     .arg(dist3ToCenter, 0, 'f', 2);

    m_labelResult->setText(result);
    m_btnConfirm->setEnabled(true);
    
    // 输出调试信息
    qDebug() << "[BlockDialog] 计算完成 - 圆心1:" << m_circleCenter1 
             << "圆心2:" << m_circleCenter2 
             << "半径:" << m_circleRadius;
}
