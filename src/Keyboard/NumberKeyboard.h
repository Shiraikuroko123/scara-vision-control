#pragma once
#include <QWidget>

namespace AeaQt {
class NumberKeyboard : public QWidget {
    Q_OBJECT
public:
    explicit NumberKeyboard(QWidget *parent = nullptr);
signals:
    void keyPressed(int key, QString value);
};
}
