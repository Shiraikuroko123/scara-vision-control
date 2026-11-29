#ifndef BLOCKDIALOG_H
#define BLOCKDIALOG_H

#include <QDialog>
#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QPointF>

class BlockDialog : public QDialog
{
    Q_OBJECT

public:
    explicit BlockDialog(QWidget *parent = nullptr);
    ~BlockDialog();

    // 获取计算结果
    QPointF getCircleCenter1() const { return m_circleCenter1; }
    QPointF getCircleCenter2() const { return m_circleCenter2; }
    double getCircleRadius() const { return m_circleRadius; }
    bool hasValidCircles() const { return m_hasValidCircles; }
    double m_PI = 3.14159265358979323846;
    
signals:
    void requestCurrentPosition(); // 请求获取当前位置

public slots:
    void setCurrentPosition(double x, double y); // 设置当前位置

private slots:
    void onGetPoint1Clicked();
    void onGetPoint2Clicked();
    void onGetPoint3Clicked();
    void onCalculateClicked();

private:
    void setupUI();
    void calculateCircles();

    // UI 组件
    QPushButton *m_btnGetPoint1;
    QPushButton *m_btnGetPoint2;
    QPushButton *m_btnGetPoint3;
    QPushButton *m_btnCalculate;
    QPushButton *m_btnConfirm;
    QPushButton *m_btnCancel;

    QLabel *m_labelPoint1;
    QLabel *m_labelPoint2;
    QLabel *m_labelPoint3;
    QLabel *m_labelResult;

    // 数据
    QPointF m_point1;
    QPointF m_point2;
    QPointF m_point3;
    bool m_hasPoint1;
    bool m_hasPoint2;
    bool m_hasPoint3;
    bool m_waitingForPoint1;
    bool m_waitingForPoint2;
    bool m_waitingForPoint3;

    // 计算结果
    QPointF m_circleCenter1; // 第一个圆心（正侧）
    QPointF m_circleCenter2; // 第二个圆心（镜像侧）
    double m_circleRadius;
    bool m_hasValidCircles;
};

#endif // BLOCKDIALOG_H
