#include "NumberKeyboard.h"
#include <QGridLayout>
#include <QPushButton>

namespace AeaQt {
NumberKeyboard::NumberKeyboard(QWidget *parent) : QWidget(parent) {
    struct Key { const char *caption; int code; const char *value; };
    const Key keys[] = {
        {"1", Qt::Key_1, "1"}, {"2", Qt::Key_2, "2"}, {"3", Qt::Key_3, "3"}, {"⌫", Qt::Key_Backspace, ""},
        {"4", Qt::Key_4, "4"}, {"5", Qt::Key_5, "5"}, {"6", Qt::Key_6, "6"}, {"完成", Qt::Key_Return, ""},
        {"7", Qt::Key_7, "7"}, {"8", Qt::Key_8, "8"}, {"9", Qt::Key_9, "9"}, {"−", Qt::Key_Minus, "-"},
        {".", Qt::Key_Period, "."}, {"0", Qt::Key_0, "0"}, {"空格", Qt::Key_Space, " "}, {"+", Qt::Key_Plus, "+"}
    };
    auto *layout = new QGridLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    for (int i = 0; i < 16; ++i) {
        const Key entry = keys[i];
        auto *button = new QPushButton(QString::fromUtf8(entry.caption), this);
        button->setFocusPolicy(Qt::NoFocus);
        button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        layout->addWidget(button, i / 4, i % 4);
        connect(button, &QPushButton::clicked, this, [this, entry]() {
            emit keyPressed(entry.code, QString::fromUtf8(entry.value));
        });
    }
}
}
