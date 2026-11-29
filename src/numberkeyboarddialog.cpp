#include "NumberKeyboardDialog.h"
#include "public_macro.h"
#include <QDebug>
#include <QLineEdit>
#include <QTextEdit>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QDesktopWidget>
#include <QApplication>
#include <QPushButton>
#include <QVBoxLayout>
#include <QMouseEvent>
#include <QTextCursor>
#include <QHideEvent>
#include <QScreen> // 使用QScreen替代QDesktopWidget
#include <QTimer>

namespace AeaQt {
NumberKeyboardDialog::NumberKeyboardDialog(QWidget *parent)
    : QDialog(parent),
      m_firstInput(true)
{
    // 设置对话框样式（替代原mainContainer样式）
    setStyleSheet(
        "NumberKeyboardDialog {"
        "   background-color: #f0f0f0;"
        "   border-radius: 10px;"
        "   border: 1px solid #a0a0a0;"
        "}"
    );

    // 创建标题栏（直接作为对话框子部件）
    m_titleBar = new QWidget(this);
    m_titleBar->setObjectName("titleBar");
    m_titleBar->setFixedHeight(45);
    m_titleBar->setStyleSheet(
        "#titleBar {"
        "   background-color: #e0e0e0;"
        "   border-top-left-radius: 10px;"
        "   border-top-right-radius: 10px;"
        "}"
    );
    m_titleBar->setCursor(Qt::OpenHandCursor);

    // 标题标签
    m_titleLabel = new QLabel("数字键盘", m_titleBar);
    m_titleLabel->setStyleSheet(
        "color: #333333;"
        "font-weight: bold;"
        "padding-left: 30px;"
        "font-size: 14px;"
    );

    // 关闭按钮
    QPushButton *closeButton = new QPushButton("×", m_titleBar);
    closeButton->setFixedSize(25, 25);
    closeButton->setStyleSheet(
        "QPushButton {"
        "   border: none;"
        "   background-color: transparent;"
        "   color: #333333;"
        "   font-weight: bold;"
        "   font-size: 16px;"
        "}"
        "QPushButton:hover {"
        "   background-color: #ff5252;"
        "   border-radius: 12px;"
        "}"
    );

    // 标题栏布局
    QHBoxLayout *titleLayout = new QHBoxLayout(m_titleBar);
    titleLayout->setContentsMargins(0, 0, 5, 0);
    titleLayout->addWidget(m_titleLabel);
    titleLayout->addStretch();
    titleLayout->addWidget(closeButton);

    // 创建预览标签（显示按键累计值）
    m_previewLabel = new QLabel(this);
    m_previewLabel->setObjectName("previewLabel");
    m_previewLabel->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    m_previewLabel->setFixedHeight(32);
    m_previewLabel->setStyleSheet(
        "#previewLabel {"
        "   color: #222222;"
        "   background-color: #ffffff;"
        "   border-top: 1px solid #d0d0d0;"
        "   border-bottom: 1px solid #d0d0d0;"
        "   padding-left: 12px;"
        "   font-size: 14px;"
        "}"
    );
    m_previewLabel->setText("");

    // 创建键盘（直接作为对话框子部件）
    m_numberKeyboard = new NumberKeyboard(this);
    m_numberKeyboard->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

    // 主布局（垂直排列标题栏和键盘）
    QVBoxLayout *mainLayout = new QVBoxLayout(this);
    mainLayout->setSpacing(0);
    mainLayout->setContentsMargins(0, 0, 0, 0);
    mainLayout->addWidget(m_titleBar);
    mainLayout->addWidget(m_previewLabel);
    mainLayout->addWidget(m_numberKeyboard);  // 键盘与对话框永久绑定

    // 窗口设置
    setFixedSize(400, 380);
    setWindowFlags(Qt::Tool | Qt::FramelessWindowHint | Qt::WindowStaysOnTopHint);

    // 信号连接
    connect(m_numberKeyboard, &NumberKeyboard::keyPressed,
            this, &NumberKeyboardDialog::onNumberKeyboardKeyPressed);
    connect(closeButton, &QPushButton::clicked, this, &QDialog::close);

    // 事件过滤
    m_titleBar->installEventFilter(this);
    installEventFilter(this);
}
NumberKeyboardDialog::~NumberKeyboardDialog()
{
    // 自动删除子对象
}
void NumberKeyboardDialog::showEvent(QShowEvent *event)
{
    m_isActive = true;
    emit aboutToShow();
    // 让键盘自身获取焦点，避免因焦点仍在输入框而被立即判定为应隐藏
    this->setFocus(Qt::OtherFocusReason);
    QDialog::showEvent(event);
}
void NumberKeyboardDialog::hideEvent(QHideEvent *event)
{
    qDebug() << "NumberKeyboardDialog::hideEvent - hiding keyboard";
    emit aboutToHide();
    // 清理内部状态，确保下次调用时使用正确的目标/状态
    m_firstInput = true;
    m_targetWidget.clear();
    m_buffer.clear();
    updatePreview();
    QDialog::hideEvent(event);
}
void NumberKeyboardDialog::sendKeyEventToWidget(QWidget *widget, int key, const QString &text)
{
    if (!widget) return;

    // 发送按键按下事件
    QKeyEvent pressEvent(QEvent::KeyPress, key, Qt::NoModifier, text);
    QApplication::sendEvent(widget, &pressEvent);

    // 对于文本输入，还需要发送释放事件
    if (key == 0)
    {
        QKeyEvent releaseEvent(QEvent::KeyRelease, key, Qt::NoModifier, text);
        QApplication::sendEvent(widget, &releaseEvent);
    }
}

bool NumberKeyboardDialog::isInputWidget(QWidget *widget)
{
    return (qobject_cast<QLineEdit*>(widget) ||
            qobject_cast<QTextEdit*>(widget) ||
            qobject_cast<QSpinBox*>(widget) ||
            qobject_cast<QDoubleSpinBox*>(widget));
}

void NumberKeyboardDialog::selectAllText(QWidget *widget)
{
    if (!widget) return;

    if (QLineEdit* lineEdit = qobject_cast<QLineEdit*>(widget))
    {
        lineEdit->selectAll();
    }
    else if (QTextEdit* textEdit = qobject_cast<QTextEdit*>(widget))
    {
        textEdit->selectAll();
    }
    else if (QSpinBox* spinBox = qobject_cast<QSpinBox*>(widget))
    {
        spinBox->selectAll();
    }
    else if (QDoubleSpinBox* doubleSpinBox = qobject_cast<QDoubleSpinBox*>(widget))
    {
        doubleSpinBox->selectAll();
    }
}

void NumberKeyboardDialog::onNumberKeyboardKeyPressed(int key, const QString &value)
{
    if (m_targetWidget.isNull()) {
        this->hide();
        return;
    }

    // Enter / Return / Escape：提交缓冲并关闭
    if (key == Qt::Key_Enter || key == Qt::Key_Return || key == Qt::Key_Escape) {
        commitBufferToTarget();
        emit keyPressed(key, value);

        // 延迟隐藏，确保事件处理完成
        QTimer::singleShot(0, this, [this]() {
            this->hide();
        });
        return;
    }

    // Backspace：删除一个字符
    if (key == Qt::Key_Backspace) {
        if (!m_buffer.isEmpty()) {
            m_buffer.chop(1);
            updatePreview();
        }
        emit keyPressed(key, value);
        return;
    }

    // 其它可见字符，添加到缓冲
    if (!value.isEmpty()) {
        // 首次输入时清空初始选择，仅影响预览缓冲
        if (m_firstInput) {
            m_buffer.clear();
            m_firstInput = false;
        }

        // 对负号进行简单处理：若缓冲为空则作为前缀，否则按字符追加
        if (value == "-") {
            if (m_buffer.isEmpty()) {
                m_buffer.append(value);
            } else {
                m_buffer.append(value);
            }
        } else {
            m_buffer.append(value);
        }
        updatePreview();
        emit keyPressed(key, value);
        return;
    }

    // 其它未处理按键忽略
}

void NumberKeyboardDialog::setTargetWidget(QWidget *widget)
{
    qDebug() << "setTargetWidget called with widget:" << (widget ? widget->objectName() : "null");
    
    // 只有在控件有效且是输入控件时才设置目标
    if (widget && isInputWidget(widget) && widget->isVisible() && widget->isEnabled()) {
        m_targetWidget = widget;
        m_firstInput = true; // 重置首次输入状态

        // 从目标控件获取初始值填充缓冲与预览
        m_buffer.clear();
        if (QLineEdit* lineEdit = qobject_cast<QLineEdit*>(widget)) {
            m_buffer = lineEdit->text();
        }
        else if (QTextEdit* textEdit = qobject_cast<QTextEdit*>(widget)) {
            m_buffer = textEdit->toPlainText();
        }
        else if (QSpinBox* spinBox = qobject_cast<QSpinBox*>(widget)) {
            m_buffer = QString::number(spinBox->value());
        }
        else if (QDoubleSpinBox* doubleSpinBox = qobject_cast<QDoubleSpinBox*>(widget)) {
            m_buffer = QString::number(doubleSpinBox->value());
        }

        updatePreview();
        qDebug() << "Target widget set to:" << widget->objectName();
    } else {
        m_targetWidget.clear();
        qDebug() << "Target widget set to: null (invalid widget) - widget:" << (widget ? "exists" : "null") 
                 << "isInputWidget:" << (widget ? isInputWidget(widget) : false)
                 << "visible:" << (widget ? widget->isVisible() : false)
                 << "enabled:" << (widget ? widget->isEnabled() : false);
    }
}
bool NumberKeyboardDialog::eventFilter(QObject *watched, QEvent *event)
{
    // 处理标题栏拖动事件
    if (watched == m_titleBar) {
        QMouseEvent *mouseEvent = static_cast<QMouseEvent*>(event);
        if (event->type() == QEvent::MouseButtonPress) {
            if (mouseEvent->button() == Qt::LeftButton) {
                m_dragging = true;
                m_dragPosition = mouseEvent->globalPos() - frameGeometry().topLeft();
                m_titleBar->setCursor(Qt::ClosedHandCursor);
                return true;
            }
        } else if (event->type() == QEvent::MouseMove) {
            if (m_dragging && (mouseEvent->buttons() & Qt::LeftButton)) {
                move(mouseEvent->globalPos() - m_dragPosition);
                return true;
            }
        } else if (event->type() == QEvent::MouseButtonRelease) {
            if (mouseEvent->button() == Qt::LeftButton) {
                m_dragging = false;
                m_titleBar->setCursor(Qt::OpenHandCursor);
                return true;
            }
        }
    }

    // 处理输入控件的鼠标按下事件
    if (event->type() == QEvent::MouseButtonPress) {
        QMouseEvent *mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent && mouseEvent->button() == Qt::LeftButton) {
            QWidget *widget = qobject_cast<QWidget*>(watched);
            if (widget && isInputWidget(widget)) {
                // 设置焦点并全选文本（不直接输入，仅用于用户可见选择）
                widget->setFocus();
                selectAllText(widget);

                // 设置当前控件为目标控件
                setTargetWidget(widget);

                // 确保键盘可见
                if (!this->isVisible()) {
                    this->show();
                }

                // 调整键盘位置到目标控件左下方
                QPoint globalPos = widget->mapToGlobal(QPoint(0, widget->height()));

                // 检查是否超出屏幕
                QScreen *screen = QApplication::screenAt(globalPos);
                if (!screen) screen = QApplication::primaryScreen();
                QRect screenRect = screen->availableGeometry();

                if (globalPos.y() + this->height() > screenRect.bottom()) {
                    globalPos.setY(widget->mapToGlobal(QPoint(0,0)).y() - this->height());
                }
                if (globalPos.x() + this->width() > screenRect.right()) {
                    globalPos.setX(screenRect.right() - this->width());
                }

                this->move(globalPos);

                return true;
            }
        }
    }
    else if (watched == this)
    {
        if (event->type() == QEvent::FocusOut)
        {
            QWidget *newFocus = QApplication::focusWidget();
            // 当焦点不在键盘或输入控件时隐藏
            if (!newFocus || (!isAncestorOf(newFocus) && !isInputWidget(newFocus)))
            {
                hide();
            }
        }
    }

    // 处理控件的焦点事件
    if (event->type() == QEvent::FocusIn) {
        QWidget *widget = qobject_cast<QWidget*>(watched);
        if (widget && isInputWidget(widget)) {
            qDebug() << "FocusIn event on input widget:" << widget->objectName();
            // 只有当键盘活跃时才设置目标控件
            if (m_isActive) {
                setTargetWidget(widget);

                // 全选文本
                selectAllText(widget);

                // 确保键盘可见
                bool wasVisible = this->isVisible();
                if (!wasVisible) {
                    this->show();
                }

                // 调整键盘位置到目标控件左下方
                QPoint globalPos = widget->mapToGlobal(QPoint(0, widget->height()));

                // 检查是否超出屏幕
                QScreen *screen = QApplication::screenAt(globalPos);
                if (!screen) screen = QApplication::primaryScreen();
                QRect screenRect = screen->availableGeometry();

                if (globalPos.y() + this->height() > screenRect.bottom()) {
                    globalPos.setY(widget->mapToGlobal(QPoint(0,0)).y() - this->height());
                }
                if (globalPos.x() + this->width() > screenRect.right()) {
                    globalPos.setX(screenRect.right() - this->width());
                }

                // 只有首次显示或位置变化时才移动
                if (!wasVisible || this->pos() != globalPos) {
                    this->move(globalPos);
                }
            } else {
                qDebug() << "Keyboard is not active, ignoring FocusIn event";
            }
        }
    }
    else if (event->type() == QEvent::FocusOut) {
        QWidget *widget = qobject_cast<QWidget*>(watched);
        if (widget && isInputWidget(widget)) {
            qDebug() << "FocusOut event on input widget:" << widget->objectName();
            // 只有当新焦点不在键盘内且不为父窗口时才隐藏
            QWidget *newFocus = QApplication::focusWidget();
            if (!newFocus ||
                !(this->isAncestorOf(newFocus) ||
                  newFocus == this ||
                  (parentWidget() && parentWidget()->isAncestorOf(newFocus))))
            {
                qDebug() << "Hiding keyboard due to FocusOut";
                this->hide();
            }
        }
    }

    return QDialog::eventFilter(watched, event);
}

void NumberKeyboardDialog::setInitialValue(const QString &value)
{
    m_initialValue = value;
    m_firstInput = true; // 重置首次输入状态
    // 仅更新缓冲与预览，不立即写入目标控件
    m_buffer = value;
    updatePreview();
}

} // namespace AeaQt

// ==== private helpers ====
namespace AeaQt {

void NumberKeyboardDialog::updatePreview()
{
    if (m_previewLabel) {
        m_previewLabel->setText(m_buffer);
    }
}

void NumberKeyboardDialog::commitBufferToTarget()
{
    if (m_targetWidget.isNull())
        return;

    // 确保目标控件有焦点
    if (!m_targetWidget->hasFocus())
    {
        m_targetWidget->setFocus();
    }

    // 将缓冲内容一次性写入目标控件
    if (QLineEdit* lineEdit = qobject_cast<QLineEdit*>(m_targetWidget))
    {
        lineEdit->setText(m_buffer);
    }
    else if (QTextEdit* textEdit = qobject_cast<QTextEdit*>(m_targetWidget))
    {
        textEdit->setPlainText(m_buffer);
    }
    else if (QSpinBox* spinBox = qobject_cast<QSpinBox*>(m_targetWidget))
    {
        bool ok = false;
        int v = m_buffer.trimmed().toInt(&ok);
        if (ok) spinBox->setValue(v);
    }
    else if (QDoubleSpinBox* doubleSpinBox = qobject_cast<QDoubleSpinBox*>(m_targetWidget))
    {
        bool ok = false;
        double v = m_buffer.trimmed().toDouble(&ok);
        if (ok) doubleSpinBox->setValue(v);
    }
}

}
