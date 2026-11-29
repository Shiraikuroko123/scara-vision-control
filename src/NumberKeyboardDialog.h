#ifndef NUMBERKEYBOARDDIALOG_H
#define NUMBERKEYBOARDDIALOG_H

#include <QDialog>
#include "Keyboard/NumberKeyboard.h"
#include <QLineEdit>
#include <QTextEdit>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QHBoxLayout>
#include <QPointer>
#include <QKeyEvent>

namespace AeaQt {

class NumberKeyboardDialog : public QDialog
{
    Q_OBJECT
public:
    explicit NumberKeyboardDialog(QWidget *parent = nullptr);
    ~NumberKeyboardDialog();

    bool eventFilter(QObject *watched, QEvent *event) override;
    void setInitialValue(const QString &value); // 设置初始值
    void setTargetWidget(QWidget *widget);

    // 新增方法：检查键盘是否活跃
    bool isActive() const { return m_isActive; }
    void setActive(bool active) { m_isActive = active; }

    // 控制是否使用模拟事件
    void disableSimulateEvents(bool disable) { m_disableSimulateEvents = disable; }

    // 辅助函数
    static bool isInputWidget(QWidget *widget);
    static void selectAllText(QWidget *widget);
    QWidget* getTargetWidget() const { return m_targetWidget; }
signals:
    void keyPressed(int key, QString value);
    void aboutToHide(); // 窗口即将隐藏
    void aboutToShow(); // 新增信号：窗口即将显示

protected:
    void hideEvent(QHideEvent *event) override; // 重写隐藏事件
    void showEvent(QShowEvent *event) override; // 新增：重写显示事件

private slots:
    void onNumberKeyboardKeyPressed(int key, const QString &value);

private:
    QString m_initialValue; // 存储初始值
    NumberKeyboard *m_numberKeyboard;
    QWidget *m_titleBar;
    QLabel *m_titleLabel;
    QLabel *m_previewLabel; // 预览显示按键累计值
    bool m_dragging = false;
    QPoint m_dragPosition;
    bool m_firstInput; // 首次输入状态
    QPointer<QWidget> m_targetWidget; // 使用QPointer自动处理失效
    QString m_buffer; // 按键缓冲池
    bool m_isActive = false; // 新增：键盘活跃状态

    // 是否禁用模拟事件标志
    bool m_disableSimulateEvents = false;

    // 发送模拟按键事件
    void sendKeyEventToWidget(QWidget *widget, int key, const QString &text = QString());

    // 更新预览标签与提交缓冲池
    void updatePreview();
    void commitBufferToTarget();
};

} // namespace AeaQt
#endif // NUMBERKEYBOARDDIALOG_H
