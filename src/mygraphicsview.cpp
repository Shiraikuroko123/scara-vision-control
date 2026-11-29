#include "MyGraphicsView.h"
#include "qgraphicsview.h"
#include <QWheelEvent>
#include <QGraphicsPixmapItem>
#include <QDebug>
#include <QMenu>

// 构造函数
MyGraphicsView::MyGraphicsView(QWidget *parent)
    : QGraphicsView(parent), m_isDragging(false)
{
    //启用鼠标跟踪
    setMouseTracking(true);
    // 设置变换锚点为鼠标所在位置，这样缩放时会以鼠标位置为中心
    setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
}

// 重写 wheelEvent() 方法
void MyGraphicsView::wheelEvent(QWheelEvent *event)
{
    // 确定缩放中心：如果正在拖动，使用拖动开始时的位置；否则使用当前鼠标位置
    QPointF scenePosBefore;
    QPoint viewportPos;

    if (m_isDragging) {
        // 正在拖动时，使用拖动开始时的场景位置作为缩放中心
        scenePosBefore = m_dragStartScenePos;
        // 需要将场景位置转换为视图坐标，用于后续计算
        viewportPos = mapFromScene(scenePosBefore);
    } else {
        // 未拖动时，使用当前鼠标位置
        viewportPos = event->pos();
        scenePosBefore = mapToScene(viewportPos);
    }

    // 计算缩放因子
    double scaleFactor = 1.15;
    if (event->angleDelta().y() < 0) {
        scaleFactor = 1.0 / scaleFactor;
    }

    // 检查缩放限制
    QTransform t = transform();
    double currentScale = t.m11(); // 假设 uniform scaling
    double newScale = currentScale * scaleFactor;

    if (newScale < MIN_SCALE || newScale > MAX_SCALE) {
        event->ignore();
        return;
    }

    // 执行缩放
    scale(scaleFactor, scaleFactor);

    // 获取缩放后对应视图位置在场景中的位置
    QPointF scenePosAfter = mapToScene(viewportPos);

    // 计算场景坐标的偏移量
    QPointF sceneDelta = scenePosBefore - scenePosAfter;

    // 获取当前视图中心对应的场景位置
    QPointF currentCenter = mapToScene(viewport()->rect().center());

    // 计算新的视图中心位置，使得缩放后目标场景位置保持不变
    QPointF newCenter = currentCenter + sceneDelta;

    // 设置新的视图中心
    centerOn(newCenter);

    event->accept();
}

// 鼠标按下事件，开始拖动
void MyGraphicsView::mousePressEvent(QMouseEvent *event)
{
    // 仅在非直线规划模式下启用左键拖动视图，避免与点选规划冲突
    if (event->button() == Qt::LeftButton && !m_linePlanningActive)
    {
        m_isDragging = true;  // 开始拖动
        m_lastMousePos = event->pos();  // 记录鼠标按下位置
        m_dragStartScenePos = mapToScene(event->pos());  // 记录拖动开始时的场景位置
        setCursor(Qt::ClosedHandCursor);  // 改变鼠标光标为手形
    }

    QGraphicsView::mousePressEvent(event);  // 调用基类的事件处理
}

// 鼠标移动事件，拖动视图
void MyGraphicsView::mouseMoveEvent(QMouseEvent *event)
{
    if (m_isDragging)
    {
        // 计算鼠标移动的距离（视图坐标）
        QPoint delta = event->pos() - m_lastMousePos;

        // 通过调整滚动条实现平移，效果等同于拖动滚动条
        // 鼠标向右拖动，内容向左移动 => 滚动条数值减小
        horizontalScrollBar()->setValue(horizontalScrollBar()->value() - delta.x());
        verticalScrollBar()->setValue(verticalScrollBar()->value() - delta.y());

        m_lastMousePos = event->pos();  // 更新鼠标位置
        event->accept();
    }
    QPointF scenePos = mapToScene(event->pos());  // 获取鼠标在 QGraphicsScene 中的坐标

    // 获取当前场景

    QGraphicsScene* scene = this->scene();
    if (!scene || scene->items().isEmpty()) return;

    // 获取 QGraphicsPixmapItem（假设它是第一个 item）
    QGraphicsPixmapItem* pixmapItem = dynamic_cast<QGraphicsPixmapItem*>(scene->items().first());
    if (!pixmapItem) return;

    // 获取图像在 QGraphicsScene 里的实际显示区域
    QRectF sceneImageRect = pixmapItem->sceneBoundingRect();

    // 获取 pixmap（图像）的原始尺寸（真实像素大小）
    QSize originalSize = pixmapItem->pixmap().size();

    // 如果鼠标在图像范围内
    if (sceneImageRect.contains(scenePos))
    {
        // 计算缩放比例
        qreal scaleX = originalSize.width() / sceneImageRect.width();
        qreal scaleY = originalSize.height() / sceneImageRect.height();

        // 计算鼠标在原始图像上的坐标
        int imgX = static_cast<int>((scenePos.x() - sceneImageRect.left()) * scaleX);
        int imgY = static_cast<int>((scenePos.y() - sceneImageRect.top()) * scaleY);

        // 防止越界
        imgX = qBound(0, imgX, originalSize.width() - 1);
        imgY = qBound(0, imgY, originalSize.height() - 1);

        emit mouseMoved(imgX, imgY);
    }

    // 无论是否有底图，都发射场景坐标（用于坐标提示）
    emit sceneMouseMoved(scenePos.x(), scenePos.y());

    QGraphicsView::mouseMoveEvent(event);  // 调用基类的事件处理
}

// 鼠标释放事件，停止拖动
void MyGraphicsView::mouseReleaseEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton)
    {
        m_isDragging = false;  // 停止拖动
        setCursor(Qt::ArrowCursor); // 恢复鼠标光标
    }
    QGraphicsView::mouseReleaseEvent(event);  // 调用基类的事件处理
}

void MyGraphicsView::contextMenuEvent(QContextMenuEvent *event)
{
    QMenu menu(this);
    QAction *drawAction = menu.addAction(tr("Draw"));
    QAction *deleteAction = menu.addAction(tr("Delete"));

    QAction *selected = menu.exec(event->globalPos());
    if (selected == drawAction)
    {
        emit contextDrawRequested();
    }
    else if (selected == deleteAction)
    {
        emit contextDeleteRequested();
    }
}


