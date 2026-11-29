#ifndef MYGRAPHICSVIEW_H
#define MYGRAPHICSVIEW_H

#include <QGraphicsView>
#include <QWheelEvent>
#include <QGraphicsPixmapItem>
#include <QPixmap>
#include <QAbstractItemModel>
#include <QMenu>
#include <QContextMenuEvent>
#include <QScrollBar>

class MyGraphicsView : public QGraphicsView
{
    Q_OBJECT
public:
    explicit MyGraphicsView(QWidget *parent = nullptr);
    void setLinePlanningActive(bool active) { m_linePlanningActive = active; }
    bool isLinePlanningActive() const { return m_linePlanningActive; }

protected:
    void wheelEvent(QWheelEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;    // 鼠标按下事件
    void mouseMoveEvent(QMouseEvent *event) override;     // 鼠标移动事件
    void mouseReleaseEvent(QMouseEvent *event) override;  // 鼠标释放事件
    void contextMenuEvent(QContextMenuEvent *event) override; // 右键菜单

private:
    bool m_isDragging;              // 是否正在拖动
    QPoint m_lastMousePos;          // 上一次鼠标的位置
    QPointF m_dragStartScenePos;    // 拖动开始时的场景位置（用于缩放中心）
    bool m_linePlanningActive = false;  // 直线规划状态
    // 设置最小和最大缩放比例
    const double MIN_SCALE = 0.01;  // 最小缩放比例
    const double MAX_SCALE = 50.0;  // 最大缩放比例

signals:
    void mouseMoved(int x, int y);  // 发射鼠标位置信号
    void sceneMouseMoved(double x, double y); // 发射场景坐标
    void contextDrawRequested();
    void contextDeleteRequested();
};

#endif // MYGRAPHICSVIEW_H
