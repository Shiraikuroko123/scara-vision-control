#include "dialogeditormanager.h"
#include <QLineEdit>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QTextEdit>
#include <QApplication>
#include <QDebug>
#include <QScreen> // 使用QScreen替代QDesktopWidget
#include <QMouseEvent>

DialogEditorManager::DialogEditorManager(QDialog *dialog,
                                         AeaQt::NumberKeyboardDialog *keyboard,
                                         QObject *parent)
    : QObject(parent),
    m_dialog(dialog),
    m_keyboard(keyboard)
{
    // 连接键盘信号
    if (m_keyboard)
    {
        connect(m_keyboard, &AeaQt::NumberKeyboardDialog::aboutToHide,
                this, &DialogEditorManager::handleKeyboardHidden);
        connect(m_keyboard, &AeaQt::NumberKeyboardDialog::aboutToShow,
                this, &DialogEditorManager::handleKeyboardShown);
    }
}

DialogEditorManager::~DialogEditorManager()
{
    cleanup();
}

void DialogEditorManager::setupEditors()
{
    if (!m_dialog || !m_keyboard) {
        qDebug() << "DialogEditorManager::setupEditors - dialog or keyboard is null";
        return;
    }

    // 获取对话框中的所有输入控件
    m_editors.clear();

    // 查找所有可能的输入控件
    for (QLineEdit *edit : m_dialog->findChildren<QLineEdit*>()) {
        m_editors.append(edit);
        edit->installEventFilter(this);
        qDebug() << "Added LineEdit to editors:" << edit->objectName();
    }

    for (QSpinBox *spinBox : m_dialog->findChildren<QSpinBox*>()) {
        m_editors.append(spinBox);
        spinBox->installEventFilter(this);
        qDebug() << "Added SpinBox to editors:" << spinBox->objectName();
    }

    for (QDoubleSpinBox *doubleSpinBox : m_dialog->findChildren<QDoubleSpinBox*>()) {
        m_editors.append(doubleSpinBox);
        doubleSpinBox->installEventFilter(this);
        qDebug() << "Added DoubleSpinBox to editors:" << doubleSpinBox->objectName();
    }

    for (QTextEdit *textEdit : m_dialog->findChildren<QTextEdit*>()) {
        m_editors.append(textEdit);
        textEdit->installEventFilter(this);
        qDebug() << "Added TextEdit to editors:" << textEdit->objectName();
    }

    // 设置键盘初始状态
    m_keyboard->setActive(true);
    qDebug() << "DialogEditorManager::setupEditors - Found" << m_editors.size() << "editors";
}

void DialogEditorManager::cleanup()
{
    qDebug() << "DialogEditorManager::cleanup - cleaning up" << m_editors.size() << "editors";
    
    // 移除所有事件过滤器
    for (QWidget *editor : m_editors) {
        if (editor) {
            editor->removeEventFilter(this);
        }
    }
    m_editors.clear();

    // 重置键盘状态
    if (m_keyboard) {
        m_keyboard->setActive(false);
        m_keyboard->setTargetWidget(nullptr);
        m_keyboard->hide();
        qDebug() << "DialogEditorManager::cleanup - keyboard cleaned up";
    }
}

void DialogEditorManager::handleKeyboardHidden()
{
    qDebug() << "DialogEditorManager::handleKeyboardHidden";
    // 抑制下一次 FocusIn 导致的立即显示，避免闪现又显示
    m_suppressNextFocusIn = true;
    // 要求下一次必须鼠标点击输入控件才能再次显示
    m_requireClickToShow = true;
    // 将键盘标记为非活跃，只有点击时才重新激活
    if (m_keyboard) {
        m_keyboard->setActive(false);
    }
}

void DialogEditorManager::handleKeyboardShown()
{
    qDebug() << "DialogEditorManager::handleKeyboardShown";
    // 避免在显示时因焦点改变再设置 target，统一由点击/FocusIn 控制
}

bool DialogEditorManager::eventFilter(QObject *watched, QEvent *event)
{
    QWidget *widget = qobject_cast<QWidget*>(watched);
    if (!widget || !m_editors.contains(widget) || !m_keyboard) {
        return QObject::eventFilter(watched, event);
    }

    if (event->type() == QEvent::MouseButtonPress) {
        QMouseEvent *mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() == Qt::LeftButton) {
            if (!m_keyboard->isActive()) {
                m_keyboard->setActive(true);
            }
            if (widget->isVisible() && widget->isEnabled()) {
                if (m_keyboard->getTargetWidget() != widget) {
                    qDebug() << "Setting target widget to:" << widget->objectName();
                    m_keyboard->setTargetWidget(widget);
                }
                positionKeyboard(widget);
                if (!m_keyboard->isVisible()) {
                    m_keyboard->show();
                }
                // 成功通过点击触发显示后，解除点击限制
                m_requireClickToShow = false;
            }
        }
        // 不拦截鼠标事件，交由控件自身处理
        return QObject::eventFilter(watched, event);
    }

    if (event->type() == QEvent::FocusIn) {
        if (m_suppressNextFocusIn) {
            // 跳过一次，随后解除抑制
            m_suppressNextFocusIn = false;
            return QObject::eventFilter(watched, event);
        }
        // 只有当键盘活跃时才设置目标控件
        if (m_keyboard && m_keyboard->isActive()) {
            // 若要求点击触发显示，则忽略纯焦点导致的显示
            if (m_requireClickToShow) {
                return QObject::eventFilter(watched, event);
            }
            // 确保widget有效且可见
            if (widget && widget->isVisible() && widget->isEnabled()) {
                // 只有当目标控件不同时才设置新目标
                if (m_keyboard->getTargetWidget() != widget) {
                    qDebug() << "Setting target widget to:" << widget->objectName();
                    m_keyboard->setTargetWidget(widget);
                }

                // 调整键盘位置
                positionKeyboard(widget);

                // 显示键盘
                if (!m_keyboard->isVisible()) {
                    m_keyboard->show();
                }
            } else {
                qDebug() << "Widget is invalid, visible:" << (widget ? widget->isVisible() : false) 
                         << "enabled:" << (widget ? widget->isEnabled() : false);
            }
        }

        emit editorFocusChanged(widget);
        return true;
    }
    else if (event->type() == QEvent::FocusOut) {
        // 检查新焦点是否在键盘上
        QWidget *newFocus = QApplication::focusWidget();
        if (newFocus && (newFocus == m_keyboard || m_keyboard->isAncestorOf(newFocus))) {
            // 焦点移动到键盘，不隐藏键盘
            return true;
        }

        // 焦点移动到其他控件，隐藏键盘
        if (m_keyboard->isVisible()) {
            m_keyboard->hide();
        }
        return true;
    }

    return QObject::eventFilter(watched, event);
}

void DialogEditorManager::positionKeyboard(QWidget *editor)
{
    if (!editor || !m_keyboard) {
        return;
    }

    QPoint globalPos = editor->mapToGlobal(QPoint(0, editor->height()));
    QScreen *screen = QApplication::screenAt(globalPos);
    if (!screen) screen = QApplication::primaryScreen();
    QRect screenRect = screen->availableGeometry();
    // 确保键盘不会超出屏幕底部
    if (globalPos.y() + m_keyboard->height() > screenRect.bottom()) {
        globalPos.setY(editor->mapToGlobal(QPoint(0, 0)).y() - m_keyboard->height());
    }

    // 确保键盘不会超出屏幕右侧
    if (globalPos.x() + m_keyboard->width() > screenRect.right()) {
        globalPos.setX(screenRect.right() - m_keyboard->width());
    }

    // 确保键盘不会超出屏幕左侧
    if (globalPos.x() < screenRect.left()) {
        globalPos.setX(screenRect.left());
    }

    m_keyboard->move(globalPos);
}
