#ifndef MAIN_EDITOR_WIDGET_H
#define MAIN_EDITOR_WIDGET_H

#include "main_editor_viewer.h"
#include <QGridLayout>
#include <QMainWindow>
#include <QPushButton>

class MainEditorWidget : public QWidget {
public:
    explicit MainEditorWidget(QWidget *parent = nullptr);
    ~MainEditorWidget();

protected:
    MainEditorViewer *display_window;
    std::vector<QPushButton *> quick_tools;
};

#endif
