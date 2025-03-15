#ifndef MAIN_EDITOR_WIDGET_H
#define MAIN_EDITOR_WIDGET_H

#include "main_editor_viewer.h"
#include <QGridLayout>
#include <QMainWindow>
#include <QToolButton>

class MainEditorWidget : public QWidget {
public:
    explicit MainEditorWidget(vernon::MainEditorProxy &proxy_, QWidget *parent = nullptr);
    ~MainEditorWidget();

    MainEditorViewer *display_window;
    QToolButton *quick_tools;
    QToolButton *smooth_tools;
};

#endif
