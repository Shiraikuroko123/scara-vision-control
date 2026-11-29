#ifndef DIALOGEDITORMANAGER_H
#define DIALOGEDITORMANAGER_H

#include <QObject>
#include <QDialog>
#include <QPointer>
#include <QList>
#include "numberkeyboarddialog.h"

class DialogEditorManager : public QObject
{
    Q_OBJECT
public:
    explicit DialogEditorManager(QDialog *dialog,
                                 AeaQt::NumberKeyboardDialog *keyboard,
                                 QObject *parent = nullptr);
    ~DialogEditorManager();

    void setupEditors(); // 设置所有编辑器
    void cleanup(); // 清理资源

signals:
    void editorFocusChanged(QWidget *editor);

private slots:
    void handleKeyboardHidden();
    void handleKeyboardShown();

private:
    QPointer<QDialog> m_dialog;
    AeaQt::NumberKeyboardDialog *m_keyboard;
    QList<QWidget*> m_editors; // 所有编辑器列表
    bool m_suppressNextFocusIn = false; // 抑制一次 FocusIn 触发的自动显示
    bool m_requireClickToShow = false;  // 隐藏后需要一次鼠标点击才允许再次显示

    void positionKeyboard(QWidget *editor);
    bool eventFilter(QObject *watched, QEvent *event) override;
};

#endif // DIALOGEDITORMANAGER_H
