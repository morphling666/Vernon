#ifndef WIDGET_CREATOR
#define WIDGET_CREATOR

#include "reflection/reflection.h"
#include <QComboBox>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QWidget>
#include <any>
#include <stack>

template <typename ReflectableType> void createWidget(QWidget *widget, QGridLayout *layout, ReflectableType &&obj) {
    std::forward<ReflectableType>(obj).createWidget(widget, layout);
}

#endif
